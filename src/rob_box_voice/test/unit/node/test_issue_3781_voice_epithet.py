"""#3781 (ADR-0164 этап 8): кличка голоса — по тому, что человек говорит.

Кличка при знакомстве словарная; когда голос замолчал, его речь встречи уходит вопросом к модели, а код проверяет
ответ и решает по «отжигу» ядра (``rob_box_core.persona``). Проверяется решение узла вокруг ядра: что считается речью
этого голоса, когда и сколько раз спрашивать, что делать с отказом. БД — настоящая ``SpeakerDatabase`` во временном
файле; облако, часы и потоки подставные.
"""

from __future__ import annotations

import asyncio
import functools
import json
import os
import sys
import threading
import time
import types
from pathlib import Path
from typing import Any, Callable, List, Optional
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

from rob_box_core import epithets, persona  # noqa: E402
from rob_box_voice import speaker_id_node as sid_node  # noqa: E402
from rob_box_voice.core import echo_window, epithet_exchange  # noqa: E402
from rob_box_voice.core import voice_epithet as ve  # noqa: E402
from rob_box_voice.utils import speaker_persona  # noqa: E402
from rob_box_voice.utils.speaker_embeddings import SpeakerDatabase, SpeakerMatch  # noqa: E402

SOLDER = (
    "робот я опять спалил жало у паяльника",
    "надо заказать новое жало и канифоль",
    "а плату я потом сам перепаяю",
)
SPEECH = "Паяет платы, жалеет жало паяльника"


def proposal(epithet: str, speech: str = SPEECH) -> str:
    return json.dumps({"appearance": "", "speech": speech, "epithet": epithet}, ensure_ascii=False)


def face(epithet: str, speaker_id: Optional[str] = None) -> str:
    """Сообщение галереи об одном лице: кличка и связанный с ним голос."""
    return json.dumps({"version": 1, "people": [{"epithet": epithet, "speaker_id": speaker_id}]}, ensure_ascii=False)


class _Log:
    def __init__(self) -> None:
        self.lines: List[str] = []
        self.warnings: List[str] = []

    def info(self, line: str) -> None:
        self.lines.append(line)

    def warning(self, line: str) -> None:
        self.warnings.append(line)


class Stand:
    """Пересмотр кличек с часами, облаком и потоками в руках теста."""

    def __init__(self, db: SpeakerDatabase, per_hour: int = 6) -> None:
        self.db, self.log = db, _Log()
        started = time.time() - 1000.0
        self.t = 1000.0
        self.wall = lambda: started + self.t  # профиль заводится в настоящие часы (``created_at``)
        self.e2e = False
        self.answer: Any = proposal("Повелитель паяльника")
        self.facts: List[str] = []
        self.asked: List[str] = []
        self.faces = epithet_exchange.FaceEpithets()
        self.spawn: Callable[[Callable[[], None]], None] = lambda run: run()
        self.submit: Callable[[Callable[[], Any]], Any] = lambda run: run()
        self._phrases = 0
        self.epithets = self.restarted(per_hour)

    def restarted(self, per_hour: int = 6) -> ve.VoiceEpithets:
        """Узел перезапущен: память пустая, БД и часы те же."""
        self.epithets = ve.VoiceEpithets(
            lambda: self.db,
            submit=lambda run: self.submit(run),
            log=self.log,
            ask=self._ask,
            facts=lambda speaker_id: list(self.facts),
            budget=persona.CallBudget(per_window=per_hour),
            faces=self.faces,
            e2e=lambda: self.e2e,
            clock=lambda: self.t,
            wall=self.wall,
            spawn=lambda run: self.spawn(run),
        )
        return self.epithets

    def _ask(self, prompt: str) -> str:
        self.asked.append(prompt)
        if isinstance(self.answer, Exception):
            raise self.answer
        return self.answer

    def says(self, speaker_id: str, *phrases: str) -> None:
        for text in phrases:
            self._phrases += 1
            self.epithets.on_utterance(f"u{self._phrases}", text)
            self.epithets.on_speaker(f"u{self._phrases}", speaker_id)
            self.t += 5.0

    def silence(self, seconds: float = ve.QUIET_S) -> None:
        self.t += seconds
        self.epithets.review_due()

    def history(self, speaker_id: str) -> List[tuple]:
        profile = self.db.get_speaker_profile(speaker_id)
        return [(entry["new"], entry["reason"]) for entry in profile["epithet_history"]]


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


def _voice(db: SpeakerDatabase, epithet: str = "Барон", *, name: str = "Петя", seed: int = 1,
           reason: str = epithets.REASON_FIRST_SEEN) -> str:
    speaker_id = db.register(name, _embedding(seed))
    db.set_epithet(speaker_id, epithet, reason)
    return speaker_id


# --- кличка по словам человека ---------------------------------------------------------------------------------------


def test_epithet_comes_from_what_the_person_said(db, stand):
    voice = _voice(db)
    stand.says(voice, *SOLDER)
    stand.silence()

    assert len(stand.asked) == 1
    assert all(phrase in stand.asked[0] for phrase in SOLDER)
    assert stand.history(voice) == [
        ("Барон", epithets.REASON_FIRST_SEEN),
        ("Повелитель паяльника", persona.REASON_PERSONA_DEEDS),
    ]
    assert speaker_persona.load_persona(db, voice)["speech"] == SPEECH


def test_log_names_the_change_but_not_the_description(db, stand):
    """Кличка и причина — в журнале, рассказ о человеке — только в БД."""
    voice = _voice(db)
    stand.says(voice, *SOLDER)
    stand.silence()

    line = stand.log.lines[-1]
    assert voice[:8] in line and "«Барон» → «Повелитель паяльника»" in line and "фраз 3" in line
    assert not any(SPEECH in logged or SOLDER[0] in logged for logged in stand.log.lines)


@pytest.mark.parametrize("voice_first", [True, False])
def test_text_and_voice_of_one_phrase_meet_in_any_order(db, stand, voice_first):
    voice = _voice(db)
    for number, phrase in enumerate(SOLDER):
        halves = [
            functools.partial(stand.epithets.on_speaker, f"p{number}", voice),
            functools.partial(stand.epithets.on_utterance, f"p{number}", phrase),
        ]
        for half in halves if voice_first else reversed(halves):
            half()
    stand.silence()
    assert len(stand.asked) == 1 and SOLDER[2] in stand.asked[0]


def test_phrase_of_another_voice_is_not_material(db, stand):
    petya, anya = _voice(db), _voice(db, "Конфуций", name="Аня", seed=2)
    stand.says(petya, *SOLDER)
    stand.says(anya, "мне нравится играть в шахматы по вечерам")
    stand.silence()
    assert len(stand.asked) == 1 and "шахматы" not in stand.asked[0]
    assert db.get_epithet(anya) == "Конфуций"


def test_facts_of_the_memory_go_to_the_question(db, stand):
    """Знакомый с фактами: на первое описание хватает одной фразы."""
    voice = _voice(db)
    stand.facts = ["чинит радиоприёмники"]
    stand.says(voice, SOLDER[0])
    stand.silence()
    assert "чинит радиоприёмники" in stand.asked[0]
    assert db.get_epithet(voice) == "Повелитель паяльника"

    stand.t += ve.VISIT_GAP_S + 1
    stand.says(voice, SOLDER[1])
    stand.silence()
    assert len(stand.asked) == 1, "описание уже есть — одной фразы на новое мало"


def test_little_material_waits_for_more_phrases(db, stand):
    voice = _voice(db)
    stand.says(voice, SOLDER[0], "да", SOLDER[1])
    stand.silence()
    stand.silence()
    assert stand.asked == [] and db.get_epithet(voice) == "Барон"

    stand.says(voice, SOLDER[2])
    stand.silence()
    assert len(stand.asked) == 1
    assert all(phrase in stand.asked[0] for phrase in SOLDER) and "\n- да\n" not in stand.asked[0]


# --- когда и сколько раз ---------------------------------------------------------------------------------------------


def test_talking_voice_is_not_reviewed(db, stand):
    voice = _voice(db)
    stand.says(voice, *SOLDER)
    stand.silence(ve.QUIET_S / 2)
    stand.says(voice, "и ещё надо купить припой потоньше")
    stand.silence(ve.QUIET_S / 2)
    assert stand.asked == []
    stand.silence(ve.QUIET_S / 2)
    assert len(stand.asked) == 1 and "припой потоньше" in stand.asked[0]


def test_one_question_per_visit(db, stand):
    voice = _voice(db)
    stand.says(voice, *SOLDER)
    stand.silence()
    stand.says(voice, *SOLDER)
    stand.silence()
    assert len(stand.asked) == 1

    stand.t += ve.VISIT_GAP_S + 1
    stand.says(voice, *SOLDER)
    stand.silence()
    assert len(stand.asked) == 2


def test_restart_in_the_same_visit_does_not_ask_again(db, stand):
    voice = _voice(db)
    stand.says(voice, *SOLDER)
    stand.silence()
    stand.restarted()
    stand.says(voice, *SOLDER)
    stand.silence()
    assert len(stand.asked) == 1


def test_epithet_settles_with_visits(db, stand):
    """«Отжиг»: равноценная кличка меняется в первые встречи, дальше — нет."""
    voice = _voice(db)
    for label in ("Повелитель паяльника", "Хранитель канифоли", "Укротитель плат", "Рыцарь жала", "Магистр припоя"):
        stand.answer = proposal(label)
        stand.says(voice, *SOLDER)
        stand.silence()
        stand.t += ve.VISIT_GAP_S + 1
    assert len(stand.asked) == 5
    assert db.get_epithet(voice) == "Укротитель плат"
    assert "кличка остыла" in stand.log.lines[-1]


def test_hourly_limit_is_shared_by_all_voices(db):
    stand = Stand(db, per_hour=1)
    first, second = _voice(db), _voice(db, "Конфуций", name="Аня", seed=2)
    stand.says(first, *SOLDER)
    stand.says(second, *SOLDER)
    stand.silence()
    stand.silence()
    assert len(stand.asked) == 1
    assert any("потолок" in line for line in stand.log.lines)

    stand.answer = proposal("Хранитель канифоли")
    stand.silence(persona.HOUR_SEC)
    assert len(stand.asked) == 2 and db.get_epithet(second) == "Хранитель канифоли"


def test_one_review_at_a_time(db, stand):
    waiting: List[Callable[[], None]] = []
    stand.spawn = waiting.append
    stand.says(_voice(db), *SOLDER)
    stand.says(_voice(db, "Конфуций", name="Аня", seed=2), *SOLDER)
    stand.silence()
    stand.silence()
    assert len(waiting) == 1
    waiting.pop()()
    stand.silence()
    assert len(waiting) == 1


# --- отказ -----------------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("answer", [TimeoutError("нет ответа"), "не JSON", proposal("Мастер", speech="")])
def test_failure_keeps_the_epithet_and_retries_once_later(db, stand, answer):
    voice = _voice(db)
    stand.answer = answer
    stand.says(voice, *SOLDER)
    stand.silence()
    assert db.get_epithet(voice) == "Барон" and len(stand.log.warnings) == 1
    stand.silence(ve.PAUSE_S / 2)
    assert len(stand.asked) == 1, "пауза после отказа"

    stand.silence(ve.PAUSE_S)
    assert len(stand.asked) == 2 and all(phrase in stand.asked[1] for phrase in SOLDER)
    stand.silence(ve.PAUSE_S)
    assert len(stand.asked) == ve.MAX_FAILURES, "дальше — только в следующую встречу"

    stand.answer = proposal("Повелитель паяльника")
    stand.t += ve.VISIT_GAP_S + 1
    stand.says(voice, *SOLDER)
    stand.silence()
    assert db.get_epithet(voice) == "Повелитель паяльника"


def test_epithet_of_another_person_is_refused(db, stand):
    """Кличка занята — прежняя остаётся, описание записано, второй раз за встречу не спрашивается."""
    voice = _voice(db)
    _voice(db, "Повелитель паяльника", name="Аня", seed=2)
    stand.says(voice, *SOLDER)
    stand.silence()
    stand.silence(ve.PAUSE_S)
    assert db.get_epithet(voice) == "Барон" and len(stand.asked) == 1
    assert speaker_persona.load_persona(db, voice)["speech"] == SPEECH


def test_name_of_a_known_person_is_not_an_epithet(db, stand):
    voice = _voice(db)
    _voice(db, "Конфуций", name="Аня", seed=2)
    stand.answer = proposal("Грустная Аня")
    stand.says(voice, *SOLDER)
    stand.silence()
    assert db.get_epithet(voice) == "Барон"


def test_epithet_given_by_a_person_stays(db, stand):
    voice = _voice(db, "Шеф", reason=epithets.REASON_USER_OVERRIDE)
    stand.says(voice, *SOLDER)
    stand.silence()
    assert len(stand.asked) == 1 and db.get_epithet(voice) == "Шеф"


def test_forgotten_person_is_not_written_back(db, stand):
    """«Забудь меня», пока модель думает: ответ некому записывать."""
    voice = _voice(db)
    waiting: List[Callable[[], None]] = []
    stand.spawn = waiting.append
    stand.says(voice, *SOLDER)
    stand.silence()
    db.delete_speaker(voice)
    waiting.pop()()
    assert db.get_speaker_profile(voice) is None and stand.log.warnings == []

    stand.says(voice, *SOLDER)
    stand.silence()
    assert waiting == []


def test_closing_node_drops_the_answer(db, stand):
    """Пул биометрии уже закрыт: поток пересмотра заканчивается молча."""
    voice = _voice(db)
    waiting: List[Callable[[], None]] = []
    stand.spawn = waiting.append
    stand.says(voice, *SOLDER)
    stand.silence()

    def closed(run: Callable[[], Any]) -> None:
        raise RuntimeError("cannot schedule new futures after shutdown")

    stand.submit = closed
    waiting.pop()()
    assert db.get_epithet(voice) == "Барон"


def test_e2e_run_does_not_touch_the_profiles(db, stand):
    voice = _voice(db)
    stand.e2e = True
    stand.says(voice, *SOLDER)
    stand.silence()
    stand.e2e = False
    stand.silence()
    assert stand.asked == [] and speaker_persona.note_heard(db, voice, stand.wall(), ve.VISIT_GAP_S).number == 1


# --- лица (этап 9) ---------------------------------------------------------------------------------------------------


def test_voice_of_a_known_face_is_described_but_not_renamed(db, stand):
    """Кличку пары даёт лицо; от пересмотра нужно описание: из него лицо узнаёт, что человек говорит."""
    voice = _voice(db)
    stand.faces.feed(face("Бородач", voice))
    stand.says(voice, *SOLDER)
    stand.silence()
    assert len(stand.asked) == 1 and stand.history(voice) == [("Барон", epithets.REASON_FIRST_SEEN)]
    assert speaker_persona.load_persona(db, voice)["speech"] == SPEECH
    assert voice[:8] in stand.log.lines[-1] and "кличку пары даёт лицо" in stand.log.lines[-1]


def test_epithet_of_a_stranger_face_is_refused(db, stand):
    voice = _voice(db)
    stand.faces.feed(face("Повелитель паяльника"))
    stand.says(voice, *SOLDER)
    stand.silence()
    assert db.get_epithet(voice) == "Барон"


def test_settled_epithet_is_released_when_a_stranger_face_has_it(db, stand):
    """Лицо связали с другим голосом, кличка ушла с лицом: двоих одинаково не зовём, как бы она ни «остыла»."""
    voice = _voice(db)
    for label in ("Повелитель паяльника", "Хранитель канифоли", "Укротитель плат", "Рыцарь жала"):
        stand.answer = proposal(label)
        stand.says(voice, *SOLDER)
        stand.silence()
        stand.t += ve.VISIT_GAP_S + 1
    assert db.get_epithet(voice) == "Укротитель плат"

    stand.faces.feed(face("укротитель плат", "другой голос"))
    stand.says(voice, *SOLDER)
    stand.silence()
    assert db.get_epithet(voice) == "Рыцарь жала"


def test_epithet_given_by_a_person_is_kept_even_if_a_face_has_it(db, stand):
    voice = _voice(db, "Шеф", reason=epithets.REASON_USER_OVERRIDE)
    stand.faces.feed(face("Шеф"))
    stand.says(voice, *SOLDER)
    stand.silence()
    assert len(stand.asked) == 1 and db.get_epithet(voice) == "Шеф"


# --- обвязка узла ----------------------------------------------------------------------------------------------------


@pytest.fixture()
def node(db):
    """SpeakerIdNode без ROS (``object.__new__``, как в тестах #1787 и #6122)."""
    instance = object.__new__(sid_node.SpeakerIdNode)
    instance._db, instance._db_lock = db, threading.Lock()
    instance._e2e_mode_active = False
    instance._result_pub = MagicMock()
    log = MagicMock()
    instance.get_logger = lambda: log
    instance.create_publisher = MagicMock()
    instance.create_subscription = MagicMock()
    instance.create_timer = MagicMock()
    return instance


def _parameters(node: Any, **values: Any) -> None:
    node.get_parameter = lambda name: types.SimpleNamespace(value=values[name])


def test_published_result_tells_whose_phrase_it_is(node):
    node._voice_epithets = MagicMock()
    match = SpeakerMatch(speaker_id="voice-1", name="Петя", confidence=0.91)
    node._publish_result(match, name_decision=sid_node.NAME_CONFIDENT, utterance_id="u1")
    node._voice_epithets.on_speaker.assert_called_once_with("u1", "voice-1")


@pytest.mark.parametrize("decision", [sid_node.NAME_TENTATIVE_SINGLE, sid_node.NAME_TENTATIVE_CONTESTED])
def test_doubtful_voice_is_nobodys_phrase(node, decision):
    node._voice_epithets = MagicMock()
    match = SpeakerMatch(speaker_id="voice-1", name="Петя", confidence=0.74)
    node._publish_result(match, name_decision=decision, utterance_id="u1")
    node._voice_epithets.on_speaker.assert_not_called()


def test_result_without_the_review_is_published_as_before(node):
    node._publish_result(None, utterance_id="u1")
    assert node._result_pub.publish.call_count == 1


def test_switched_off_review_leaves_only_the_exchange_with_faces(node):
    """Кличка пары общая и без пересмотра; рассказ о человеке при этом никуда не уходит."""
    _parameters(node, epithet_review_enabled=False)
    voice = _voice(node._db)
    speaker_persona.save_persona(node._db, voice, {"speech": SPEECH})
    assert ve.install(node, submit=lambda run: run()) is None
    assert node.create_timer.call_count == 1 and not hasattr(node, "_voice_epithets")

    [subscription] = node.create_subscription.call_args_list
    assert subscription.args[1] == epithet_exchange.FACES_TOPIC
    subscription.args[2](types.SimpleNamespace(data=face("Бородач", voice)))
    assert node._db.get_epithet(voice) == "Бородач"
    sent = [call.args[0].data for call in node.create_publisher.return_value.publish.call_args_list]
    assert len(sent) == 2 and not any(SPEECH in text for text in sent)


@pytest.mark.parametrize("face_epithet, expected", [
    ("Бородач", "Повелитель паяльника"),
    ("Повелитель паяльника", "Барон"),
])
def test_installed_review_listens_to_phrases_and_faces(node, monkeypatch, face_epithet, expected):
    _parameters(node, epithet_review_enabled=True, epithet_calls_per_hour=6, voice_facts_db_path="/tmp/tools.db")
    asked: List[str] = []
    monkeypatch.setattr(ve, "ask_minimax", lambda prompt: asked.append(prompt) or proposal("Повелитель паяльника"))
    monkeypatch.setattr(ve, "voice_facts", lambda db_path, speaker_id: [f"факт из {db_path}"])
    monkeypatch.setattr(ve, "QUIET_S", 0.0)
    voice = _voice(node._db)
    done: List[Callable[[], Any]] = []
    reviews = ve.install(node, submit=lambda run: run())
    reviews._spawn = done.append
    node.create_subscription.call_args_list[0].args[2](types.SimpleNamespace(data=face(face_epithet)))

    _msg_type, topic, on_message, _depth = node.create_subscription.call_args.args
    assert topic == echo_window.UTTERANCE_TOPIC
    for number, phrase in enumerate(SOLDER):
        on_message(types.SimpleNamespace(utterance_id=f"u{number}", text=phrase))
        ve.heard(node, {"utterance_id": f"u{number}", "speaker_id": voice})
    period, tick = node.create_timer.call_args.args
    assert period == ve.TICK_S
    tick()
    done.pop()()
    assert "факт из /tmp/tools.db" in asked[0] and node._db.get_epithet(voice) == expected


# --- вопрос модели ---------------------------------------------------------------------------------------------------


class _Provider:
    def __init__(self, reply: Optional[str]) -> None:
        self.reply, self.closed = reply, False
        self.messages: Any = None
        self.settings: Any = None

    async def complete(self, messages: Any, *, settings: Any) -> Any:
        self.messages, self.settings = messages, settings
        if self.reply is None:
            await asyncio.sleep(60)
        return types.SimpleNamespace(content=self.reply)

    async def aclose(self) -> None:
        self.closed = True


def _with_provider(monkeypatch, reply: Optional[str]) -> _Provider:
    import rob_box_harness.providers as providers

    monkeypatch.setenv("ROBOT_LLM_VERBOSE", "1")
    monkeypatch.delenv("ROBOT_LLM_VERBOSE")  # после теста переменная вернётся к прежнему
    provider = _Provider(reply)
    monkeypatch.setattr(providers, "build_minimax_provider", lambda config, **kwargs: provider)
    return provider


def test_question_is_one_message_with_a_json_answer(monkeypatch):
    provider = _with_provider(monkeypatch, "{}")
    assert ve.ask_minimax("опиши") == "{}"
    assert [(message.role, message.content) for message in provider.messages] == [("user", "опиши")]
    assert provider.settings.max_tokens == ve.ANSWER_MAX_TOKENS
    assert provider.settings.extra == dict(ve.ANSWER_EXTRA) and provider.closed


def test_words_of_the_person_stay_out_of_the_journal(monkeypatch):
    """Провайдер печатает запрос и ответ в журнал контейнера, пока ``ROBOT_LLM_VERBOSE`` не выключен."""
    _with_provider(monkeypatch, "{}")
    ve.ask_minimax("опиши")
    assert os.environ["ROBOT_LLM_VERBOSE"] == "0"
    monkeypatch.setenv("ROBOT_LLM_VERBOSE", "1")  # включили нарочно, для отладки
    ve.ask_minimax("опиши")
    assert os.environ["ROBOT_LLM_VERBOSE"] == "1"


def test_silent_cloud_does_not_hold_the_thread(monkeypatch):
    provider = _with_provider(monkeypatch, None)
    monkeypatch.setattr(ve, "ANSWER_TIMEOUT_S", 0.01)
    with pytest.raises(asyncio.TimeoutError):
        ve.ask_minimax("опиши")
    assert provider.closed
