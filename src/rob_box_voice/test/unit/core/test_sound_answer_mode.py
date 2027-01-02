"""ADR-0175 §1.2: режим «отвечай звуками» — решение кода, не второй путь звука.

Гард: число, имя и причина ошибки звуком не подменяются. Крик — весь ответ: слов рядом с ним нет.
"""

from __future__ import annotations

import inspect
import json
from pathlib import Path

import pytest

from rob_box_voice.core.sound_answer import (
    DISABLE_FORMS,
    ENABLE_FORMS,
    LOG_PREFIX,
    ModeOutcome,
    SoundAnswerGate,
    SpeechAsClip,
    choose,
    classify,
    keeps_precise_text,
    load_manifest,
    log_line,
)

_MANIFEST = Path(__file__).resolve().parents[3] / "config" / "sound_answer_manifest.json"


class _Session:
    """Сессия разговора: снимок без эпох и поколений, как у первого хода."""

    class snapshot:  # noqa: N801 — поле сессии, не тип
        session_id, epoch, session_generation = "s", 0, 0


def _wrapped(gate):
    """Обёртка порта речи и то, что из неё вышло: сказанное словами, посланные крики, строки лога."""
    spoken, published, lines = [], [], []
    clip = SpeechAsClip(
        gate, lambda *a, **k: spoken.append(a[2]) or "speech", published.append, _Session(), lines.append
    )
    return clip, spoken, published, lines


def test_every_answer_has_two_animals_and_no_foreign_files():
    body = json.loads(_MANIFEST.read_text(encoding="utf-8"))
    assert all(row["file"] == f"{row['id']}.wav" for row in body["clips"])
    loaded = load_manifest(str(_MANIFEST))
    assert loaded.version == body["version"] and len(loaded.clips) == len(body["clips"])
    assert all(len(loaded.by_role(role)) == 2 for role in ("greeting", "surprise", "confirm", "question", "refuse"))


@pytest.mark.parametrize("text, role", [
    ("Привет!", "greeting"),
    ("Хорошо!", "confirm"),
    ("Да, поехали!", "confirm"),
    ("Сейчас покажу", "confirm"),
    ("Нет!", "refuse"),
    ("А тебе сколько лет?", "question"),
    ("Ого, вот это шапка", "surprise"),
    ("Какая красивая машина!", "surprise"),
])
def test_the_mark_does_not_turn_agreement_into_surprise(text, role):
    """До 28.12 любой ответ с «!» был удивлением: и «Хорошо!», и «Нет!»."""
    assert choose(text, load_manifest(str(_MANIFEST))).reason == role


def test_the_same_answer_comes_from_another_animal_next_time(tmp_path):
    for clip in load_manifest(str(_MANIFEST)).by_role("confirm"):
        (tmp_path / clip.file).write_bytes(b"")
    gate = SoundAnswerGate(str(_MANIFEST), str(tmp_path))
    gate.observe("отвечай звуками", "s", 0)
    heard = [gate.instead_of_speech("хорошо", "s", 0) for _attempt in range(12)]
    assert set(heard) == {"dog_yes", "goose_yes"} and all(a != b for a, b in zip(heard, heard[1:]))


def test_enable_and_disable_are_closed_forms():
    assert classify("отвечай звуками") == "enable"
    assert classify("ну отвечай мне звуками пожалуйста") == "enable"
    assert classify("обычным голосом") == "disable"
    assert classify("верни обычный голос") == "disable"
    assert classify("стоп") == "stop"
    assert classify("отвечай звуками и спой") == ""
    assert all(classify(" ".join(form)) == "enable" for form in ENABLE_FORMS)
    assert all(classify(" ".join(form)) == "disable" for form in DISABLE_FORMS)


@pytest.mark.parametrize(
    "text",
    [
        "отвечай словами",
        "ну всё давай отвечай словами",
        "ладно, говори уже нормально",
        "говори, пожалуйста, по-человечески",
        "хватит рычать",
        "не рычи",
        "хватит отвечать звуками",
        "перестань говорить звуками животных",
    ],
)
def test_the_mode_is_left_in_ones_own_words(text, tmp_path):
    """27.12.2026, набор №32: на «отвечай словами» робот зарычал и рычал дальше ещё четверть часа."""
    (tmp_path / "dog_yes.wav").write_bytes(b"")
    gate = SoundAnswerGate(str(_MANIFEST), str(tmp_path))
    clip, spoken, published, _lines_out = _wrapped(gate)
    gate.observe("отвечай звуками животных", "s", 0)
    clip("t0", 0, "Хорошо")
    assert (spoken, len(published)) == ([], 1)
    assert gate.observe(text, "s", 0) == "disable"
    clip("t1", 0, "Хорошо, отвечаю словами")
    assert (spoken, len(published)) == (["Хорошо, отвечаю словами"], 1)


@pytest.mark.parametrize("text", ["говори нормально про погоду", "не говори никому", "хватит", "ответь двумя словами"])
def test_other_words_leave_the_mode_alone(text):
    assert classify(text) != "disable"


def test_precise_text_is_not_replaced_by_a_clip():
    manifest = load_manifest(str(_MANIFEST))
    for text in ("осталось 3 метра", "это Маша", "ошибка: нет файла", "не удалось открыть дверь"):
        assert keeps_precise_text(text, known_names=("Маша",))
        choice = choose(text, manifest, known_names=("Маша",))
        assert choice.clip_id is None
        assert choice.precise


def test_number_word_is_precise_text():
    """«Три метра» — точный текст, как и «3 метра». Раньше ловилась только цифра."""
    manifest = load_manifest(str(_MANIFEST))
    for text in ("три метра", "двадцать один", "осталось пять"):
        assert keeps_precise_text(text)
        assert choose(text, manifest).precise


def test_mode_lives_for_the_session_and_new_session_clears_it():
    gate = SoundAnswerGate(str(_MANIFEST), "")
    assert gate.observe("отвечай звуками", "s1", 0) == "enable"
    assert gate.active("s1", 0)
    assert gate.observe("стоп", "s1", 0) == "stop"
    assert gate.active("s1", 0)  # стоп клип рвёт, режим сессии не снимает
    assert gate.observe("обычным голосом", "s1", 0) == "disable"
    assert not gate.active("s1", 0)
    gate.observe("отвечай звуками", "s1", 0)
    gate.observe("привет", "s1", 1)  # reset: тот же session_id, поколение сессии +1
    assert not gate.active("s1", 1)


def test_reset_keeps_session_id_but_raises_generation():
    """``DialogControl.reset`` session_id не меняет — новая сессия видна по поколению, не по id."""
    from rob_box_dialog.session import Session

    session = Session("personality", clock=lambda: 0.0, session_id="s1")
    session.replace_epoch()
    assert session.snapshot.session_generation == 0  # стоп — не новая сессия
    session.reset()
    assert session.snapshot.session_id == "s1"
    assert session.snapshot.session_generation == 1


def test_missing_file_leaves_the_reply_in_words(tmp_path):
    gate = SoundAnswerGate(str(_MANIFEST), str(tmp_path))
    gate.observe("отвечай звуками", "s", 0)
    assert gate.instead_of_speech("хорошо", "s", 0) is None
    assert gate.take_outcome() == ModeOutcome("no_clip", clip_id="dog_yes", reason="no_file")


def test_speech_wrapper_does_not_speak_and_play(tmp_path):
    (tmp_path / "dog_yes.wav").write_bytes(b"")
    gate = SoundAnswerGate(str(_MANIFEST), str(tmp_path))
    clip, spoken, published, _log = _wrapped(gate)
    gate.observe("отвечай звуками", "s", 0)
    assert clip("t", 0, "хорошо") == ""
    assert spoken == []
    assert published and "dog_yes" in published[0]
    assert clip("t", 0, "осталось 3") == "speech"
    assert spoken == ["осталось 3"]
    assert len(published) == 1  # точный текст клипом не дублируется


def test_wrapper_names_its_parameters_for_the_core():
    """Ядро шлёт ``boundary``, только если порт называет этот параметр (``turn._accepts``, #4207)."""
    clip, *_rest = _wrapped(SoundAnswerGate(str(_MANIFEST), ""))
    assert list(inspect.signature(clip).parameters) == ["turn_id", "epoch", "text", "voice", "emotion", "boundary"]


def _lines(*outcomes):
    return [log_line(item) for item in outcomes]


def test_log_line_is_built_from_the_outcome_not_from_the_reply():
    """Фраза лога — из полей исхода. Текст ответа модели в строку не входит (ADR-0148)."""
    lines = _lines(
        ModeOutcome("enabled"),
        ModeOutcome("disabled"),
        ModeOutcome("clip", clip_id="bird", reason="greeting"),
        ModeOutcome("no_clip", reason="no_catalog"),
        ModeOutcome("no_clip", clip_id="bird", reason="no_file"),
        ModeOutcome("no_clip", reason="precise"),
    )
    assert lines == [
        f"{LOG_PREFIX} включён",
        f"{LOG_PREFIX} снят",
        f"{LOG_PREFIX} клип 'bird'",
        f"{LOG_PREFIX} клипа нет (каталог пуст)",
        f"{LOG_PREFIX} клипа нет (файла нет: 'bird')",
        f"{LOG_PREFIX} клипа нет (точный текст)",
    ]
    assert all("Привет, я робот" not in line for line in lines)


def test_gate_records_enable_disable_clip_and_empty_catalog(tmp_path):
    """Гейт оставляет исход, строку не пишет: логгера у модуля нет."""
    empty = tmp_path / "empty.json"
    empty.write_text('{"version": "empty", "clips": []}', encoding="utf-8")
    gate = SoundAnswerGate(str(empty), str(tmp_path))
    assert gate.observe("отвечай звуками", "s", 0) == "enable"
    assert gate.take_outcome() == ModeOutcome("enabled")
    assert gate.take_outcome() is None  # исход забран один раз
    gate.observe("отвечай звуками", "s", 0)
    assert gate.instead_of_speech("привет", "s", 0) is None
    assert gate.take_outcome() == ModeOutcome("no_clip", reason="no_catalog")
    assert gate.observe("обычным голосом", "s", 0) == "disable"
    assert gate.take_outcome() == ModeOutcome("disabled")


def test_wrapper_logs_every_step_once(tmp_path):
    (tmp_path / "bird_hello.wav").write_bytes(b"")
    gate = SoundAnswerGate(str(_MANIFEST), str(tmp_path))
    clip, _spoken, _published, lines = _wrapped(gate)
    gate.observe("отвечай звуками", "s", 0)
    clip.report()  # включение пишет ход, до ответа модели
    assert clip("t", 0, "привет") == ""
    clip.report()  # второй строки из того же шага нет
    assert lines == [f"{LOG_PREFIX} включён", f"{LOG_PREFIX} клип 'bird_hello'"]


def test_known_name_from_the_dialog_is_not_a_clip(tmp_path):
    """«Это Маша» остаётся текстом, когда имя отдаёт диалог, а не тест статическим списком."""
    (tmp_path / "dog_yes.wav").write_bytes(b"")
    gate = SoundAnswerGate(str(_MANIFEST), str(tmp_path), name_source=lambda: ("Маша",))
    gate.observe("отвечай звуками", "s", 0)
    assert gate.instead_of_speech("это Маша", "s", 0) is None
