"""#3781 (ADR-0164 этап 9): у голоса и связанного с ним лица кличка одна — сторона голоса.

Хозяин клички пары — запись лица, профиль голоса её повторяет; клички чужих лиц заняты, а лицо узнаёт от голоса, какие
клички носят голоса и что говорит его человек. БД — настоящая ``SpeakerDatabase`` во временном файле, вместо ROS —
функция ``publish`` и часы теста. Последний раздел гоняет сообщения через настоящий код лица: темы и формат общие.
"""

from __future__ import annotations

import importlib
import json
import sys
import threading
import types
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional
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

SRC = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(SRC / "rob_box_voice"))

from rob_box_core import epithets  # noqa: E402
from rob_box_voice import speaker_id_node as sid_node  # noqa: E402
from rob_box_voice.core import epithet_exchange as ex  # noqa: E402
from rob_box_voice.utils import speaker_persona  # noqa: E402
from rob_box_voice.utils.speaker_embeddings import SpeakerDatabase  # noqa: E402

SINGS = "Поёт под гитару и просит подпевать"


def face(epithet: str, speaker_id: Optional[str] = None) -> Dict[str, Optional[str]]:
    return {"epithet": epithet, "speaker_id": speaker_id}


def gallery(*people: Dict[str, Optional[str]], version: int = ex.VERSION) -> str:
    """Сообщение лица: клички записей и голоса, с которыми они связаны."""
    return json.dumps({"version": version, "stamp": 1.0, "people": list(people)}, ensure_ascii=False)


class _Log:
    def __init__(self) -> None:
        self.lines: List[str] = []

    def info(self, line: str) -> None:
        self.lines.append(line)


class Stand:
    """Обмен с лицом; ``now`` — часы, ``sent`` — сообщения лицу, ``active`` — какая БД сейчас у узла."""

    def __init__(self, db: SpeakerDatabase, *, with_speech: bool = True) -> None:
        self.db, self.log, self.now = db, _Log(), 1000.0
        self.active: Callable[[], Optional[SpeakerDatabase]] = lambda: db
        self.sent: List[Dict[str, Any]] = []
        self.faces = ex.FaceEpithets()
        self.exchange = ex.EpithetExchange(
            lambda: self.active(),
            self.faces,
            publish=lambda text: self.sent.append(json.loads(text)),
            log=self.log,
            with_speech=with_speech,
            clock=lambda: self.now,
        )

    def sees(self, *people: Dict[str, Optional[str]]) -> None:
        """Пришло сообщение лица, профили сверены."""
        assert self.faces.feed(gallery(*people)) == ""
        self.exchange.tick()

    def history(self, speaker_id: str) -> List[tuple]:
        return [(entry["new"], entry["reason"]) for entry in self.db.get_speaker_profile(speaker_id)["epithet_history"]]


def _embedding(seed: int) -> np.ndarray:
    vector = np.random.default_rng(seed).standard_normal(256).astype(np.float32)
    return vector / np.linalg.norm(vector)


@pytest.fixture()
def db(tmp_path):
    database = SpeakerDatabase(str(tmp_path / "speakers.db"))
    yield database
    database.close()


@pytest.fixture()
def stand(db):
    return Stand(db)


def _voice(db: SpeakerDatabase, epithet: Optional[str] = "Барон", *, name: str = "Петя", seed: int = 1,
           reason: str = epithets.REASON_FIRST_SEEN, speech: str = "") -> str:
    speaker_id = db.register(name, _embedding(seed))
    if epithet:
        db.set_epithet(speaker_id, epithet, reason)
    if speech:
        speaker_persona.save_persona(db, speaker_id, {"speech": speech})
    return speaker_id


# --- кличка лица — в профиле голоса ----------------------------------------------------------------------------------


def test_voice_takes_the_epithet_of_its_face(db, stand):
    voice = _voice(db)
    stand.sees(face("Певец", voice))
    assert stand.history(voice) == [("Барон", epithets.REASON_FIRST_SEEN), ("Певец", ex.REASON)]
    assert any(voice[:8] in line and "«Барон» → «Певец»" in line for line in stand.log.lines)

    written = len(stand.log.lines)
    stand.sees(face("Певец", voice))
    assert len(stand.history(voice)) == 2 and len(stand.log.lines) == written, "повторять нечего"

    stand.sees(face("Гитарист", voice))
    assert stand.history(voice)[-1] == ("Гитарист", ex.REASON)


def test_voice_without_an_epithet_takes_it_too(db, stand):
    voice = _voice(db, None)
    stand.sees(face("Певец", voice))
    assert db.get_epithet(voice) == "Певец"


def test_other_faces_do_not_rename_the_voice(db, stand):
    voice = _voice(db)
    stand.sees(face("Певец"), face("Шахматист", "голоса-нет-в-базе"))
    assert stand.history(voice) == [("Барон", epithets.REASON_FIRST_SEEN)]


def test_epithet_given_by_a_person_is_not_replaced(db, stand):
    voice = _voice(db, "Шеф", reason=epithets.REASON_USER_OVERRIDE)
    stand.sees(face("Певец", voice))
    assert db.get_epithet(voice) == "Шеф"


def test_the_eldest_of_several_faces_names_the_voice(db, stand):
    """Лицо старого облика и нового связаны с одним голосом: кличка — первой записи, а не чья пришла последней."""
    voice = _voice(db)
    stand.sees(face("Певец", voice), face("Бородач", voice))
    stand.exchange.tick()
    assert stand.history(voice)[1:] == [("Певец", ex.REASON)]


def test_e2e_database_is_neither_renamed_nor_shown(db, stand):
    voice = _voice(db)
    stand.active = lambda: None
    stand.sees(face("Певец", voice))
    assert db.get_epithet(voice) == "Барон" and stand.sent == []

    stand.active = lambda: db
    stand.exchange.tick()
    assert db.get_epithet(voice) == "Певец" and len(stand.sent) == 1


@pytest.mark.parametrize("message, reason", [
    ("не json", "JSONDecodeError"),
    ("[]", "TypeError"),
    (gallery(face("Бородач"), version=2), "версия 2"),
    (json.dumps({"version": 1}), "KeyError"),
    (json.dumps({"version": 1, "people": ["Бородач"]}), "TypeError"),
])
def test_refused_message_leaves_the_previous_faces(message, reason):
    faces = ex.FaceEpithets()
    assert faces.feed(gallery(face("Певец", "voice-a"), face("Шахматист"))) == ""
    assert reason in faces.feed(message)
    assert faces.linked() == {"voice-a": "Певец"} and faces.taken("voice-a") == ["Шахматист"]


# --- профили — лицу --------------------------------------------------------------------------------------------------


def test_every_profile_is_listed_but_only_the_linked_voice_is_described(db, stand):
    """Что говорит человек без связи с лицом, лицу не нужно: у лица эта строка идёт в облако."""
    singer = _voice(db, "Певец", speech=SINGS)
    stranger = _voice(db, "Конфуций", name="Аня", seed=2, speech="Рассуждает о времени")
    fresh = _voice(db, None, name="Оля", seed=3)
    stand.sees(face("Певец", singer), face("Шахматист"))

    assert stand.sent == [{
        "version": 1,
        "stamp": 1000.0,
        "speakers": [
            {"speaker_id": singer, "epithet": "Певец", "speech": SINGS},
            {"speaker_id": stranger, "epithet": "Конфуций"},
            {"speaker_id": fresh, "epithet": None},
        ],
    }]
    assert not any(SINGS in line for line in stand.log.lines), "рассказ о человеке в журнал не пишется"


def test_speech_stays_home_while_the_review_is_off(db):
    stand = Stand(db, with_speech=False)
    voice = _voice(db, speech=SINGS)
    stand.sees(face("Певец", voice))
    assert stand.sent[-1]["speakers"] == [{"speaker_id": voice, "epithet": "Певец"}]


def test_broken_description_is_an_undescribed_voice(db, stand):
    voices = [_voice(db, name=f"Голос {number}", seed=number) for number in range(3)]
    for voice, raw in zip(voices, ("{обрыв", '["список"]', '{"speech": null}')):
        db._conn.execute("UPDATE speakers SET persona=? WHERE speaker_id=?", (raw, voice))
    stand.sees(*(face(f"Лицо {voice[:4]}", voice) for voice in voices))
    assert [sorted(row) for row in stand.sent[-1]["speakers"]] == [["epithet", "speaker_id"]] * 3


def test_list_goes_out_on_change_and_once_a_minute(db, stand):
    voice = _voice(db)
    stand.exchange.tick()
    stand.now += ex.TICK_S
    stand.exchange.tick()
    assert len(stand.sent) == 1, "ничего не изменилось"

    db.set_epithet(voice, "Конфуций", epithets.REASON_FIRST_SEEN)
    stand.exchange.tick()
    db.delete_speaker(voice)
    stand.exchange.tick()
    assert [len(message["speakers"]) for message in stand.sent] == [1, 1, 0], "и смена клички, и уход голоса"

    stand.now += ex.PUBLISH_EVERY_S
    stand.exchange.tick()
    assert len(stand.sent) == 4 and len(stand.log.lines) == 3, "повтор — без строки в журнале"


# --- узел ------------------------------------------------------------------------------------------------------------


@pytest.fixture()
def node(db):
    """SpeakerIdNode без ROS (``object.__new__``, как в тестах #1787 и #6122)."""
    instance = object.__new__(sid_node.SpeakerIdNode)
    instance._db, instance._db_lock = db, threading.Lock()
    instance._e2e_mode_active = False
    log = MagicMock()
    instance.get_logger = lambda: log
    instance.create_publisher = MagicMock()
    instance.create_subscription = MagicMock()
    instance.create_timer = MagicMock()
    return instance


def _sent(node: Any) -> List[Dict[str, Any]]:
    return [json.loads(call.args[0].data) for call in node.create_publisher.return_value.publish.call_args_list]


def test_node_tells_the_face_at_once_and_repeats_the_epithet_of_the_face(node):
    voice = _voice(node._db)
    ex.install(node, submit=lambda run: run(), with_speech=True)
    assert node.create_publisher.call_args.args[1] == ex.VOICES_TOPIC
    assert [message["speakers"][0]["epithet"] for message in _sent(node)] == ["Барон"], "не дожидаясь таймера"

    _msg_type, topic, on_message, _qos = node.create_subscription.call_args.args
    assert topic == ex.FACES_TOPIC
    on_message(types.SimpleNamespace(data=gallery(face("Певец", voice))))
    assert node._db.get_epithet(voice) == "Певец" and len(_sent(node)) == 2

    node._db.delete_speaker(voice)
    period, tick = node.create_timer.call_args.args
    assert period == ex.TICK_S
    tick()
    assert _sent(node)[-1]["speakers"] == []


def test_node_reports_a_message_it_cannot_read(node):
    ex.install(node, submit=lambda run: run(), with_speech=True)
    on_message = node.create_subscription.call_args.args[2]
    on_message(types.SimpleNamespace(data=gallery(version=2)))
    assert "версия 2" in node.get_logger().warning.call_args.args[0]


def test_node_leaves_the_profiles_alone_during_an_e2e_run(node):
    voice = _voice(node._db)
    node._e2e_mode_active = True
    ex.install(node, submit=lambda run: run(), with_speech=True)
    node.create_subscription.call_args.args[2](types.SimpleNamespace(data=gallery(face("Певец", voice))))
    assert node._db.get_epithet(voice) == "Барон" and _sent(node) == []


def test_epithet_of_a_face_is_not_given_to_a_new_voice(node):
    """Словарная кличка новичка: занятую лицом другого человека не берём, даже если голосов с ней нет."""
    voice = _voice(node._db, None)
    *busy, free = epithets.DEFAULT_POOL_NEUTRAL
    node._face_epithets = ex.FaceEpithets()
    node._face_epithets.feed(gallery(*(face(label) for label in busy)))
    node._ensure_epithet(voice)
    assert node._db.get_epithet(voice) == free


# --- один формат на двоих --------------------------------------------------------------------------------------------


@pytest.fixture()
def face_side(monkeypatch):
    """Настоящая сторона лица. Пакет лица голосу не зависимость: путь к нему — только на время теста."""
    monkeypatch.syspath_prepend(str(SRC / "rob_box_perception"))
    return importlib.import_module("rob_box_perception.epithet_exchange")


def test_both_sides_name_the_same_topics_and_version(face_side):
    assert (ex.FACES_TOPIC, ex.VOICES_TOPIC, ex.VERSION) == (
        face_side.FACES_TOPIC, face_side.VOICES_TOPIC, face_side.VERSION
    )


def test_voice_reads_what_the_face_publishes(db, stand, face_side):
    voice = _voice(db)
    rows = [
        types.SimpleNamespace(epithet=epithet, speaker_id=speaker_id)
        for epithet, speaker_id in (("Певец", voice), ("Шахматист", None))
    ]
    sent: List[str] = []
    face_side.FaceEpithetsTopic(sent.append, lambda: rows).tick()
    assert stand.faces.feed(sent[0]) == ""
    assert stand.faces.linked() == {voice: "Певец"} and stand.faces.taken(voice) == ["Шахматист"]


def test_face_reads_what_the_voice_publishes(db, stand, face_side):
    singer = _voice(db, "Певец", speech=SINGS)
    _voice(db, "Конфуций", name="Аня", seed=2)
    stand.sees(face("Певец", singer))

    voices = face_side.VoiceRoster()
    assert voices.feed(json.dumps(stand.sent[0], ensure_ascii=False)) == ""
    assert voices.taken(singer) == ["Конфуций"] and voices.speech(singer) == SINGS
    assert not voices.gone(singer) and voices.gone("удалённый голос")
