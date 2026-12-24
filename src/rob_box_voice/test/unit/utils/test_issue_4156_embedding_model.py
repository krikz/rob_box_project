"""Issue #4156 — у каждого эталона в базе голосов записано, какая модель его посчитала.

Векторы двух моделей между собой несравнимы: косинус resemblyzer-эталона с вектором CAM++ — случайное число, а не
похожесть. Поэтому после смены модели робот сравнивает только эталоны той, что включена, прежние же лежат нетронутыми:
вернули прежнюю модель — вернулись и голоса, которые она знала. Имя, кличка, факты и лицо висят на ``speaker_id``
(профиле), а не на эталоне, и от смены модели не зависят.

Модель здесь поддельная: имя и косинус. Какой она бывает на самом деле — ``core/test_voice_model.py``.
"""

from __future__ import annotations

import importlib.util
import sqlite3
import sys
import types
from pathlib import Path

import numpy as np
import pytest

from rob_box_voice.core import voice_model

# Модуль грузим по пути: ``rob_box_voice.utils`` тянет pyaudio, которого в CI нет (тот же приём, что у соседей).
_SPEAKER_EMB = Path(__file__).resolve().parents[3] / "rob_box_voice" / "utils" / "speaker_embeddings.py"
_spec = importlib.util.spec_from_file_location("rob_box_voice.utils.speaker_embeddings", _SPEAKER_EMB)
se = importlib.util.module_from_spec(_spec)
sys.modules["rob_box_voice.utils.speaker_embeddings"] = se
_spec.loader.exec_module(se)

OLD_DIM = 256
NEW_DIM = 192
NEW_MODEL = "campplus-test"


def _voice(seed: int, dim: int) -> np.ndarray:
    vector = np.random.default_rng(seed).standard_normal(dim).astype(np.float32)
    return vector / np.linalg.norm(vector)


@pytest.fixture()
def use_model(monkeypatch):
    """``use_model(NEW_MODEL)`` — процесс считает голоса новой моделью; ``use_model(None)`` — снова resemblyzer."""
    original = voice_model.active()

    def _use(name, embed=None):
        fake = types.SimpleNamespace(name=name, similarity=original.similarity, embed=embed)
        monkeypatch.setattr(voice_model, "_active", fake if name else original)

    return _use


@pytest.fixture()
def db(tmp_path):
    database = se.SpeakerDatabase(str(tmp_path / "speakers.db"))
    yield database
    database.close()


def _stored(db) -> list:
    return db._conn.execute("SELECT speaker_id, model, LENGTH(embedding) / 4 FROM embeddings ORDER BY id").fetchall()


def test_base_written_before_the_column_belongs_to_resemblyzer(tmp_path):
    """База робота на 24.12: 24 профиля, 30 векторов, колонки нет. Обновление её не теряет и узнаёт прежних."""
    path = tmp_path / "speakers.db"
    owner = _voice(1, OLD_DIM)
    before = sqlite3.connect(str(path))
    before.executescript(
        """
        CREATE TABLE speakers (speaker_id TEXT PRIMARY KEY, name TEXT NOT NULL, created_at REAL NOT NULL);
        CREATE TABLE embeddings (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            speaker_id TEXT NOT NULL REFERENCES speakers(speaker_id) ON DELETE CASCADE,
            embedding BLOB NOT NULL,
            created_at REAL NOT NULL
        );
        INSERT INTO speakers VALUES ('owner', 'Денчик', 1.0);
        """
    )
    before.execute(
        "INSERT INTO embeddings (speaker_id, embedding, created_at) VALUES ('owner', ?, 1.0)", (owner.tobytes(),)
    )
    before.commit()
    before.close()

    for _ in range(2):  # второй запуск колонку уже видит
        database = se.SpeakerDatabase(str(path))
        assert _stored(database) == [("owner", voice_model.RESEMBLYZER, OLD_DIM)]
        assert database.identify(owner).name == "Денчик"
        database.close()


def test_new_reference_carries_the_name_of_its_model(db, use_model):
    """Все дороги записи: имя, дозапись в галерею, профиль без имени."""
    old = db.register("Денчик", _voice(1, OLD_DIM), duration_sec=5.0)
    use_model(NEW_MODEL)
    new = db.register("Иван", _voice(2, NEW_DIM), duration_sec=5.0)
    assert db.append_reference_embedding(new, "Иван", _voice(3, NEW_DIM))
    unnamed = db.unnamed.register(_voice(4, NEW_DIM), duration_sec=5.0).speaker_id

    assert _stored(db) == [
        (old, voice_model.RESEMBLYZER, OLD_DIM),
        (new, NEW_MODEL, NEW_DIM),
        (new, NEW_MODEL, NEW_DIM),
        (unnamed, NEW_MODEL, NEW_DIM),
    ]


def test_references_of_another_model_are_not_compared_even_at_the_same_size(db, use_model):
    """Одинаковая длина вектора ещё не делает модели сравнимыми: решает имя, а не размерность."""
    voice = _voice(1, NEW_DIM)
    use_model("другая модель на 192 числа")
    db.register("Денчик", voice, duration_sec=5.0)

    use_model(NEW_MODEL)
    assert db.identify(voice) is None
    assert db.identify_candidates(voice, top_n=5) == []


def test_switching_back_returns_the_voices_the_old_model_knew(db, use_model):
    old_voice, new_voice = _voice(1, OLD_DIM), _voice(2, NEW_DIM)
    owner = db.register("Денчик", old_voice, duration_sec=5.0)
    use_model(NEW_MODEL)
    stranger = db.unnamed.register(new_voice, duration_sec=5.0).speaker_id
    assert db.identify(new_voice).speaker_id == stranger

    use_model(None)
    assert db.identify(old_voice).speaker_id == owner
    assert [match.speaker_id for match in db.identify_candidates(old_voice, top_n=5)] == [owner]


def test_gallery_grows_for_the_active_model_from_zero(db, use_model):
    """Полная галерея прежней модели не мешает новой набрать свои эталоны (#2747: рост до ``GALLERY_WARMUP_SIZE``)."""
    owner = db.register("Денчик", _voice(1, OLD_DIM), duration_sec=5.0)
    db.append_reference_embedding(owner, "Денчик", _voice(2, OLD_DIM))
    assert db.gallery_size(owner) == 2

    use_model(NEW_MODEL)
    assert db.gallery_size(owner) == 0
    db.append_reference_embedding(owner, "Денчик", _voice(3, NEW_DIM))
    assert db.gallery_size(owner) == 1

    use_model(None)
    assert db.gallery_size(owner) == 2


def test_owner_reintroduces_himself_and_keeps_his_profile(db, use_model):
    """Как владелец переедет на новую модель: робот его не узнал, завёл профиль без имени, услышал «я Денчик».

    Имя уходит безымянному, наружу — тёзка (повод спросить «ты тот самый?»), а «да» сливает новый профиль в прежний:
    ``speaker_id`` с историей, кличкой и лицом тот же, эталоны обеих моделей при нём.
    """
    owner = db.register("Денчик", _voice(1, OLD_DIM), duration_sec=5.0)
    use_model(NEW_MODEL)
    voice = _voice(2, NEW_DIM)
    stranger = db.unnamed.register(voice, duration_sec=5.0).speaker_id

    outcome = db.register_or_merge("Денчик", voice, duration_sec=5.0)
    assert (outcome.speaker_id, outcome.claimed_unnamed) == (stranger, True)
    assert (outcome.twin_speaker_id, outcome.twin_score) == (owner, None), "сравнить не с чем — похожести нет"

    assert db.merge_speakers(stranger, owner) == 2
    assert db.identify(voice).speaker_id == owner
    use_model(None)
    assert db.identify(_voice(1, OLD_DIM)).speaker_id == owner


# ── Дорога от PCM до вектора ──────────────────────────────────────────────────


@pytest.fixture()
def one_second_of_speech(monkeypatch):
    """Энкодер и VAD подменены: вся секунда — речь, resemblyzer отвечает своим вектором."""
    encoder = types.SimpleNamespace(embed_utterance=lambda wav: _voice(9, OLD_DIM))
    monkeypatch.setattr(se, "_load_resemblyzer", lambda: True)
    monkeypatch.setattr(se, "_encoder", encoder)
    package = types.SimpleNamespace(VoiceEncoder=None, preprocess_wav=lambda pcm, source_sr: np.asarray(pcm))
    monkeypatch.setitem(sys.modules, "resemblyzer", package)
    return b"\x00\x10" * se.SAMPLE_RATE


def test_embed_audio_asks_the_active_model(db, use_model, one_second_of_speech):
    assert db.embed_audio_ex(one_second_of_speech).embedding.size == OLD_DIM

    heard = []
    use_model(NEW_MODEL, embed=lambda wav, fallback: heard.append(len(wav)) or _voice(5, NEW_DIM))
    result = db.embed_audio_ex(one_second_of_speech)

    assert result.embedding.size == NEW_DIM and result.voiced_sec == pytest.approx(1.0)
    assert heard == [se.SAMPLE_RATE], "модель получает речь после VAD, 16 кГц"


def test_no_vector_means_no_result(db, use_model, one_second_of_speech):
    """Модель не смогла (мало речи, NaN) — фраза без вектора, а не вектор из мусора."""
    use_model(NEW_MODEL, embed=lambda wav, fallback: None)

    assert db.embed_audio_ex(one_second_of_speech) is None
