"""Общая кличка лица и связанного с ним голоса (#3781, ADR-0164 §4.1, этап 9) — сторона лица.

Хранилище — настоящий ``FaceStore`` на ``tmp_path``, модель — подставная функция, фоновый поток — синхронный или
отложенный ``runner``. Голоса приходят тем же JSON, что и темой ``/voice/speaker/epithets``.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Callable, Dict, List, Optional

import numpy as np
import pytest

_PKG_ROOT = Path(__file__).resolve().parents[2]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from rob_box_core import epithets, persona  # noqa: E402
from rob_box_perception import epithet_exchange as ex  # noqa: E402
from rob_box_perception import face_epithet as fe  # noqa: E402
from rob_box_perception import face_store as fs  # noqa: E402

pytestmark = pytest.mark.unit

JPEG = b"\xff\xd8face"
LANDMARKS = [0.4, 0.4, 0.6, 0.4, 0.5, 0.5, 0.42, 0.6, 0.58, 0.6]
SINGS = "Поёт под гитару и просит подпевать"


def roster(*voices: Dict[str, Any], version: int = ex.VERSION) -> str:
    return json.dumps({"version": version, "stamp": 1.0, "speakers": list(voices)}, ensure_ascii=False)


def voice(speaker_id: str, epithet: Optional[str] = None, speech: str = "") -> Dict[str, Any]:
    return {"speaker_id": speaker_id, "epithet": epithet, "speech": speech}


class Stand:
    """Галерея с неймером: ``answer`` — что ответит модель, ``now`` — часы."""

    def __init__(self, root: Path, *, mode: str = fs.MODE_WORKSHOP, per_hour: int = 20) -> None:
        self.root, self.now, self.answer = root, 1000.0, self.reply("Бородач")
        self.calls: List[str] = []
        self.jpegs: List[bytes] = []
        self.lines: List[str] = []
        self.queue: Optional[List[Callable[[], None]]] = None
        self.store = fs.FaceStore(root=str(root), mode=mode, clock=lambda: self.now)
        self.budget = persona.CallBudget(per_window=per_hour)
        self.namer = fe.FaceEpithetNamer(
            self.store, describer=self._describe, budget=self.budget, session_id="s1", clock=lambda: self.now,
            runner=self._run, log_fn=lambda level, line: self.lines.append(f"{level} {line}"),
        )
        self.pairs = ex.PairEpithets(
            lambda: fs.epithet_rows(self.store), self.namer, clock=lambda: self.now, log=self.lines.append
        )

    @staticmethod
    def reply(epithet: str, speech: str = "") -> str:
        return json.dumps({"appearance": "Борода, очки", "speech": speech, "epithet": epithet}, ensure_ascii=False)

    def _describe(self, jpeg: bytes, prompt: str, schema: Dict[str, Any]) -> Any:
        self.calls.append(prompt)
        self.jpegs.append(jpeg)
        if isinstance(self.answer, Exception):
            raise self.answer
        return self.answer

    def _run(self, job: Callable[[], None]) -> None:
        if self.queue is None:
            job()
        else:
            self.queue.append(job)

    def meet(self, face: int = 0, snapshot: Optional[bytes] = JPEG) -> str:
        """Встреча: новое лицо или знакомое; ``face`` — чьё."""
        self.now += 60.0
        vector = np.zeros(8, dtype=np.float32)
        vector[face] = 1.0
        match = self.store.record_encounter(vector, snapshot=snapshot)
        args = {"snapshot": snapshot, "landmarks": LANDMARKS, "face_px": 120.0,
                "encounter_count": match.encounter_count}
        (self.namer.on_new_face if match.is_new else self.namer.on_known_meeting)(match.person_id, **args)
        return match.person_id

    def known(self, epithet: str = "Бородач", *, linked: Optional[str] = "voice-a", face: int = 0) -> str:
        """Давно знакомое лицо с остывшей кличкой, связанное с голосом; счёт вызовов модели — с нуля."""
        self.answer = self.reply(epithet)
        for _ in range(5):
            person_id = self.meet(face)
        assert self.row(person_id).epithet == epithet
        if linked:
            self.store.attach_name(person_id, f"Имя{face}", speaker_id=linked)
        self.calls.clear()
        return person_id

    def hear(self, *voices: Dict[str, Any]) -> None:
        assert self.namer.voices.feed(roster(*voices)) == ""

    def row(self, person_id: str) -> fs.EpithetRow:
        return next(row for row in fs.epithet_rows(self.store) if row.person_id == person_id)

    def restarted(self) -> "Stand":
        """Узел перезапустили: та же папка, память процесса пустая."""
        again = Stand(self.root)
        again.now, again.answer = self.now, self.answer
        return again


@pytest.fixture
def stand(tmp_path: Path) -> Stand:
    return Stand(tmp_path)


# ── Темы ──────────────────────────────────────────────────────────────────────


def test_faces_topic_lists_epithets_and_links_but_no_names(stand):
    linked = stand.known("Певец", linked="voice-a", face=0)
    stand.known("Шахматист", linked=None, face=1)
    stand.store.record_encounter(np.eye(8, dtype=np.float32)[2])  # записи без клички в списке нет
    sent: List[str] = []
    topic = ex.FaceEpithetsTopic(sent.append, lambda: fs.epithet_rows(stand.store), clock=lambda: 7.0)

    assert topic.tick()
    assert json.loads(sent[0]) == {
        "version": 1,
        "stamp": 7.0,
        "people": [{"epithet": "Певец", "speaker_id": "voice-a"}, {"epithet": "Шахматист", "speaker_id": None}],
    }
    assert stand.row(linked).name not in sent[0]


def test_faces_topic_goes_out_on_change_and_once_a_minute(stand):
    person_id = stand.known(linked=None)
    sent: List[str] = []
    log: List[str] = []
    topic = ex.FaceEpithetsTopic(
        sent.append, lambda: fs.epithet_rows(stand.store), clock=lambda: stand.now, log=log.append
    )
    assert topic.tick(), "первое сообщение - сразу"
    stand.now += ex.CHECK_EVERY_S
    assert not topic.tick(), "ничего не изменилось"
    stand.store.attach_name(person_id, "Пётр", speaker_id="voice-a")
    assert topic.tick(), "связь с голосом - сразу"
    stand.now += ex.PUBLISH_EVERY_S
    assert topic.tick(), "повтор раз в минуту"
    assert len(sent) == 3 and len(log) == 2


@pytest.mark.parametrize("message, reason", [
    ("не json", "JSONDecodeError"),
    ("[]", "TypeError"),
    (roster(voice("voice-b"), version=2), "версия 2"),
    (json.dumps({"version": 1}), "KeyError"),
    (json.dumps({"version": 1, "speakers": ["voice-b"]}), "TypeError"),
])
def test_refused_message_leaves_the_previous_voices(message, reason):
    voices = ex.VoiceRoster()
    assert voices.feed(roster(voice("voice-a", "Певец", SINGS))) == ""
    assert reason in voices.feed(message)
    assert voices.taken(None) == ["Певец"] and voices.speech("voice-a") == SINGS


def test_before_the_first_message_nothing_is_known_about_voices():
    voices = ex.VoiceRoster()
    assert voices.taken(None) == [] and voices.speech("voice-a") == "" and not voices.gone("voice-a")
    voices.feed(roster(voice("voice-b")))
    assert voices.gone("voice-a") and not voices.gone("voice-b")


# ── Рождение клички пары ──────────────────────────────────────────────────────


def test_linked_voice_gives_the_pair_a_new_epithet_from_look_and_speech(stand):
    person_id = stand.known("Бородач")
    stand.hear(voice("voice-a", "Певец", SINGS))
    stand.answer = stand.reply("Певец", speech="Поёт под гитару")

    assert stand.pairs.tick()
    assert SINGS in stand.calls[0] and stand.jpegs[-1] == JPEG
    assert "Нынешняя кличка" not in stand.calls[0], "прежняя кличка модели не подсказана"
    row = stand.row(person_id)
    assert (row.epithet, row.reason, row.paired_with) == ("Певец", persona.REASON_PERSONA_DEEDS, "voice-a")
    assert "«Бородач» → «Певец»" in stand.lines[-1] and "общая с голосом voice-a" in stand.lines[-1]

    assert not stand.pairs.tick() and len(stand.calls) == 1, "кличка пары рождается один раз"
    again = stand.restarted()
    again.hear(voice("voice-a", "Певец", SINGS))
    assert not again.pairs.tick() and again.calls == [], "и перезапуск узла её не повторяет"


def test_voice_without_a_name_shares_the_epithet_and_keeps_it_after_the_introduction(stand):
    """#3781: человек ещё не представился, а кличка у его лица и голоса уже одна."""
    person_id = stand.known(linked=None)
    stand.hear(voice("voice-a", "Певец", SINGS))
    assert not stand.pairs.tick(), "связи нет - нет и пары"

    assert fs.link_voice(stand.store, person_id, "voice-a", "")
    stand.answer = stand.reply("Гитарист")
    assert stand.pairs.tick()
    row = stand.row(person_id)
    assert (row.name, row.speaker_id, row.epithet, row.paired_with) == (None, "voice-a", "Гитарист", "voice-a")
    sent: List[str] = []
    assert ex.FaceEpithetsTopic(sent.append, lambda: fs.epithet_rows(stand.store)).tick()
    assert json.loads(sent[0])["people"] == [{"epithet": "Гитарист", "speaker_id": "voice-a"}]

    assert fs.link_voice(stand.store, person_id, "voice-a", "Пётр")
    assert not stand.pairs.tick() and len(stand.calls) == 1, "имя тем же голосом - пара та же"
    assert stand.row(person_id).epithet == "Гитарист"


def test_the_pair_waits_until_the_voice_is_described(stand):
    person_id = stand.known()
    stand.hear(voice("voice-a", "Певец"))
    assert not stand.pairs.tick()
    stand.hear(voice("voice-a", "Певец", SINGS))
    stand.answer = stand.reply("Гитарист")
    assert stand.pairs.tick() and stand.row(person_id).epithet == "Гитарист"


def test_a_meeting_gives_the_pair_its_epithet_too(stand):
    person_id = stand.known()
    stand.hear(voice("voice-a", "Певец", SINGS))
    stand.answer = stand.reply("Гитарист")
    stand.meet()
    assert stand.row(person_id).epithet == "Гитарист" and stand.row(person_id).paired_with == "voice-a"
    assert not stand.pairs.tick()


def test_after_birth_the_epithet_cools_down_as_usual(stand):
    person_id = stand.known()
    stand.hear(voice("voice-a", "Певец", SINGS))
    stand.answer = stand.reply("Гитарист")
    stand.pairs.tick()
    stand.answer = stand.reply("Трубадур")
    stand.meet()
    assert stand.row(person_id).epithet == "Гитарист" and "кличка остыла" in stand.lines[-1]


def test_epithet_of_the_linked_voice_is_free_and_of_another_is_taken(stand):
    person_id = stand.known()
    stand.hear(voice("voice-a", "Гитарист", SINGS), voice("voice-b", "Певец"))
    stand.answer = stand.reply("Певец")
    stand.pairs.tick()
    assert stand.row(person_id).epithet == "Бородач" and epithets.REJECT_TAKEN in stand.lines[-1]
    stand.answer = stand.reply("Гитарист")
    stand.meet()
    assert stand.row(person_id).epithet == "Гитарист"


@pytest.mark.parametrize("failure", [Stand.reply("Незнакомец"), TimeoutError("облако молчит")])
def test_failed_birth_is_retried_later_and_not_forever(stand, failure):
    person_id = stand.known()
    stand.hear(voice("voice-a", "Певец", SINGS))
    stand.answer = failure
    assert stand.pairs.tick()
    assert stand.row(person_id).epithet == "Бородач" and stand.row(person_id).paired_with is None
    assert not stand.pairs.tick(), "сразу не повторяем"
    stand.now += ex.PAIR_RETRY_S
    assert stand.pairs.tick()
    stand.now += ex.PAIR_RETRY_S
    assert not stand.pairs.tick() and len(stand.calls) == ex.PAIR_MAX_TRIES
    stand.answer = stand.reply("Гитарист")
    stand.meet()
    assert stand.row(person_id).paired_with == "voice-a", "дальше кличку пары даёт Встреча"


def test_deleted_voice_takes_its_speech_out_of_the_epithet(stand):
    person_id = stand.known()
    stand.hear(voice("voice-a", "Певец", SINGS))
    stand.answer = stand.reply("Гитарист", speech="Поёт")
    stand.pairs.tick()

    stand.hear(voice("voice-b", "Шахматист"))
    stand.answer = stand.reply("Бородач")
    assert stand.pairs.tick()
    assert SINGS not in stand.calls[-1]
    row = stand.row(person_id)
    assert (row.epithet, row.reason, row.paired_with) == ("Бородач", persona.REASON_PERSONA, None)
    assert "голоса у лица больше нет" in stand.lines[-1]
    assert not stand.pairs.tick()


def test_epithet_given_by_a_person_is_never_replaced(stand):
    person_id = stand.known()
    stand.store.set_epithet(person_id, "Капитан", epithets.REASON_USER_OVERRIDE)
    stand.hear(voice("voice-a", "Певец", SINGS), voice("voice-b", "капитан"))
    stand.answer = stand.reply("Гитарист")
    assert stand.pairs.tick()
    assert stand.row(person_id).epithet == "Капитан"
    stand.now += ex.PAIR_RETRY_S
    assert not stand.pairs.tick(), "и модель о ней больше не спрашивают"


def test_epithet_held_by_another_voice_gives_way(stand):
    person_id = stand.known(linked=None)
    stand.hear(voice("voice-b", "бородач"))
    stand.answer = stand.reply("Очкарик")
    stand.meet()
    assert stand.row(person_id).epithet == "Очкарик", "остывшая кличка уступает: у двоих одна кличка хуже новой"


# ── Когда модель не спрашивают ────────────────────────────────────────────────


def test_forgotten_record_is_neither_described_nor_resurrected(stand):
    waiting, thinking = stand.known(face=0), stand.known("Шахматист", linked="voice-b", face=1)
    stand.hear(voice("voice-a", None, SINGS), voice("voice-b", None, SINGS))
    stand.queue = []
    assert stand.pairs.tick()
    stand.store.forget(waiting)
    stand.queue.pop()()
    assert stand.calls == [], "запись забыли, пока вызов ждал очереди"

    assert stand.pairs.tick()
    answer = stand.answer
    stand.namer._describer = lambda *args: stand.store.forget(thinking) and answer
    stand.queue.pop()()
    assert fs.epithet_rows(stand.store) == [], "забыли, пока модель думала"


def test_exhibition_never_asks_the_cloud(tmp_path):
    stand = Stand(tmp_path, mode=fs.MODE_EXHIBITION)
    person_id = stand.meet()
    stand.store.attach_name(person_id, "Пётр", speaker_id="voice-a")
    stand.hear(voice("voice-a", "Певец", SINGS))
    assert not stand.pairs.tick() and stand.calls == []


def test_spent_budget_postpones_the_pair_without_losing_a_try(tmp_path):
    stand = Stand(tmp_path, per_hour=5)
    person_id = stand.known()
    stand.hear(voice("voice-a", "Певец", SINGS))
    skipped = stand.namer.stats()["epithet_skip_budget"]
    for _ in range(ex.PAIR_MAX_TRIES + 1):
        assert not stand.pairs.tick()
        stand.now += ex.PAIR_RETRY_S
    assert stand.namer.stats()["epithet_skip_budget"] == skipped, "таймер счётчик пропусков не накручивает"
    stand.now += persona.HOUR_SEC
    stand.answer = stand.reply("Гитарист")
    assert stand.pairs.tick() and stand.row(person_id).epithet == "Гитарист"


def test_record_without_a_snapshot_waits_for_a_meeting(stand):
    person_id = stand.meet(snapshot=None)
    stand.store.attach_name(person_id, "Пётр", speaker_id="voice-a")
    stand.hear(voice("voice-a", "Певец", SINGS))
    assert not stand.pairs.tick() and stand.calls == []
    assert "снимка в записи нет" in stand.lines[-1]


def test_unreadable_record_does_not_break_the_timer(stand, monkeypatch):
    def unreadable(*args: Any) -> None:
        raise OSError("диск")

    stand.known()
    stand.hear(voice("voice-a", "Певец", SINGS))
    monkeypatch.setattr(fe, "previous_face_snapshot", unreadable)
    assert not stand.pairs.tick() and stand.calls == []
    assert "диск" in stand.lines[-1]


# ── Подключение к узлу ────────────────────────────────────────────────────────


class Node:
    """Узел без ROS: что издано, кто подписан, какие таймеры, что в журнале."""

    def __init__(self) -> None:
        self.sent: Dict[str, List[str]] = {}
        self.heard: Dict[str, Callable[[Any], None]] = {}
        self.timers: List[Callable[[], None]] = []
        self.warnings: List[str] = []

    def get_logger(self) -> Any:
        return SimpleNamespace(info=lambda line: None, warning=self.warnings.append, error=self.warnings.append)

    def create_publisher(self, message_type: Any, topic: str, qos: Any) -> Any:
        sent = self.sent.setdefault(topic, [])
        return SimpleNamespace(publish=lambda message: sent.append(message.data))

    def create_subscription(self, message_type: Any, topic: str, callback: Callable[[Any], None], qos: Any) -> None:
        self.heard[topic] = callback

    def create_timer(self, period: float, callback: Callable[[], None]) -> None:
        self.timers.append(callback)


def test_attached_exchange_hears_voices_and_names_the_pair(stand, monkeypatch):
    names = ("DurabilityPolicy", "HistoryPolicy", "ReliabilityPolicy")
    policies = {name: SimpleNamespace(RELIABLE=1, TRANSIENT_LOCAL=1, KEEP_LAST=1) for name in names}
    monkeypatch.setitem(sys.modules, "rclpy.qos", SimpleNamespace(QoSProfile=dict, **policies))
    monkeypatch.setitem(sys.modules, "std_msgs.msg", SimpleNamespace(String=SimpleNamespace))
    stand.known()
    node = Node()
    ex.attach(node, stand.store, stand.namer)
    assert "Бородач" in node.sent[ex.FACES_TOPIC][0]

    node.heard[ex.VOICES_TOPIC](SimpleNamespace(data="не json"))
    assert ex.VOICES_TOPIC in node.warnings[0]
    node.heard[ex.VOICES_TOPIC](SimpleNamespace(data=roster(voice("voice-a", None, SINGS))))
    stand.answer = stand.reply("Гитарист")
    (check,) = node.timers
    check()
    check()
    assert "Гитарист" in node.sent[ex.FACES_TOPIC][-1] and len(node.warnings) == 1
