#!/usr/bin/env python3
"""
test_voice_model.py — чем считается вектор голоса и как два вектора сравниваются (#3999, #4156).

Самой ``sherpa_onnx`` в CI нет, поэтому вместо неё подделка с тем же API: ``Config.validate()``, ``Extractor.dim``,
``create_stream`` → ``accept_waveform``/``input_finished`` → ``is_ready`` → ``compute``. Чему равны настоящие векторы,
меряет стенд (docs/dialog/voice_models_2026-12-24.md); здесь — договор, на котором стоит узел: отказ новой модели
оставляет resemblyzer и называет причину, пороги узла значат одно и то же для обеих моделей.
"""

from __future__ import annotations

import json
import re
import sys
import types
from pathlib import Path

import numpy as np
import pytest

from rob_box_voice.core import voice_model

_REPO_ROOT = Path(__file__).resolve().parents[5]
_CONFIG_DIR = _REPO_ROOT / "docker" / "sound" / "config" / "voice_assistant"
_SHIPPED_PROFILE = _CONFIG_DIR / "voice_model_campplus_zh_en.json"
_NODE_YAML = _CONFIG_DIR / "speaker_id_node.yaml"

DIM = 8
SECOND = np.ones(voice_model.SAMPLE_RATE, dtype=np.float32)


class _FakeStream:
    def __init__(self) -> None:
        self.samples = np.zeros(0, dtype=np.float32)
        self.finished = False

    def accept_waveform(self, sample_rate: int, waveform: np.ndarray) -> None:
        assert sample_rate == voice_model.SAMPLE_RATE
        self.samples = waveform

    def input_finished(self) -> None:
        self.finished = True


def _fake_sherpa(vector: np.ndarray, *, weights_exist: bool = True, broken: str = "", ready: bool = True):
    """Модуль ``sherpa_onnx``, у которого любая фраза даёт ``vector``."""

    class Config:
        def __init__(self, model: str, num_threads: int, provider: str) -> None:
            self.model = model
            self.provider = provider

        def validate(self) -> bool:
            return weights_exist

    class Extractor:
        def __init__(self, config: Config) -> None:
            if broken:
                raise RuntimeError(broken)
            self.dim = len(vector)

        def create_stream(self) -> _FakeStream:
            return _FakeStream()

        def is_ready(self, stream: _FakeStream) -> bool:
            assert stream.finished, "вектор спрашивают после конца фразы"
            return ready

        def compute(self, stream: _FakeStream) -> list:
            return list(vector)

    module = types.ModuleType("sherpa_onnx")
    module.SpeakerEmbeddingExtractorConfig = Config
    module.SpeakerEmbeddingExtractor = Extractor
    return module


@pytest.fixture(autouse=True)
def _resemblyzer_after_each_test():
    """Включённая модель — состояние процесса: не оставляем её соседям."""
    yield
    voice_model.activate("")


@pytest.fixture()
def write_profile(tmp_path):
    def _write(**changes) -> str:
        data = {
            "name": "test-model",
            "weights": "/models/test.onnx",
            "mean": [0.0] * DIM,
            "mean_share": 0.4,
            "scale": [[0.56, 0.72], [0.62, 0.80], [1.0, 1.0]],
        }
        data.update(changes)
        path = tmp_path / "profile.json"
        path.write_text(json.dumps({key: value for key, value in data.items() if value is not None}), encoding="utf-8")
        return str(path)

    return _write


def _axis(index: int, dim: int = DIM) -> np.ndarray:
    vector = np.zeros(dim, dtype=np.float32)
    vector[index] = 1.0
    return vector


# ── Модель по умолчанию ───────────────────────────────────────────────────────


def test_resemblyzer_is_active_until_a_profile_is_given():
    model = voice_model.active()
    encoded = _axis(3)

    assert model.name == voice_model.RESEMBLYZER == "resemblyzer"
    assert model.embed(SECOND, lambda speech: encoded) is encoded, "вектор считает переданный энкодер"
    assert model.similarity(_axis(0), 5.0 * _axis(0)) == pytest.approx(1.0), "косинус, длина вектора не важна"
    assert model.similarity(_axis(0), _axis(1)) == pytest.approx(0.0, abs=1e-6)


# ── Модель из профиля ─────────────────────────────────────────────────────────


def test_profile_turns_the_model_on(write_profile, monkeypatch):
    monkeypatch.setitem(sys.modules, "sherpa_onnx", _fake_sherpa(30.0 * _axis(2)))

    assert voice_model.activate(write_profile()) == ""

    model = voice_model.active()
    vector = model.embed(SECOND, lambda speech: pytest.fail("resemblyzer тут ни при чём"))
    assert model.name == "test-model"
    assert vector.dtype == np.float32 and np.linalg.norm(vector) == pytest.approx(1.0), "sherpa норму не приводит"


def test_empty_path_returns_to_resemblyzer(write_profile, monkeypatch):
    monkeypatch.setitem(sys.modules, "sherpa_onnx", _fake_sherpa(_axis(2)))
    voice_model.activate(write_profile())

    assert voice_model.activate("") == ""
    assert voice_model.active().name == voice_model.RESEMBLYZER


@pytest.mark.parametrize(
    ("vector", "ready", "samples"),
    [
        (_axis(2), True, voice_model.MIN_SPEECH_SAMPLES - 1),
        (np.full(DIM, np.nan, dtype=np.float32), True, voice_model.SAMPLE_RATE),
        (np.zeros(DIM, dtype=np.float32), True, voice_model.SAMPLE_RATE),
        (_axis(2), False, voice_model.SAMPLE_RATE),
    ],
    ids=["речи меньше 0,3 с", "NaN", "нулевой вектор", "модели мало данных"],
)
def test_no_vector_instead_of_a_random_voice(write_profile, monkeypatch, vector, ready, samples):
    monkeypatch.setitem(sys.modules, "sherpa_onnx", _fake_sherpa(vector, ready=ready))
    assert voice_model.activate(write_profile()) == ""

    assert voice_model.active().embed(np.ones(samples, dtype=np.float32), None) is None


# ── Отказ: остаёмся на resemblyzer и говорим почему ───────────────────────────


@pytest.mark.parametrize(
    ("changes", "sherpa", "reason"),
    [
        ({"mean": None, "scale": None}, {}, "нет полей: mean, scale"),
        ({"name": "resemblyzer"}, {}, "занято"),
        ({"name": " "}, {}, "пустое"),
        ({"mean": [0.0, float("nan")]}, {}, "mean"),
        ({"mean_share": 1.5}, {}, "mean_share"),
        ({"scale": [[0.56, 0.72]]}, {}, "scale"),
        ({"scale": [[0.56, 0.80], [0.62, 0.72]]}, {}, "scale"),
        ({"mean": [0.0] * (DIM + 1)}, {}, f"отдаёт {DIM} чисел, а в профиле их {DIM + 1}"),
        ({}, {"weights_exist": False}, "нет файла модели /models/test.onnx"),
        ({}, {"broken": "protobuf parsing failed"}, "protobuf parsing failed"),
    ],
)
def test_bad_profile_or_weights_leave_resemblyzer(write_profile, monkeypatch, changes, sherpa, reason):
    monkeypatch.setitem(sys.modules, "sherpa_onnx", _fake_sherpa(_axis(2), **sherpa))

    refusal = voice_model.activate(write_profile(**changes))

    assert reason in refusal
    assert voice_model.active().name == voice_model.RESEMBLYZER


def test_missing_or_broken_profile_file_leaves_resemblyzer(tmp_path):
    broken = tmp_path / "broken.json"
    broken.write_text("{", encoding="utf-8")

    assert "FileNotFoundError" in voice_model.activate(str(tmp_path / "нет.json"))
    assert "JSONDecodeError" in voice_model.activate(str(broken))
    assert voice_model.active().name == voice_model.RESEMBLYZER


def test_missing_package_leaves_resemblyzer(write_profile, monkeypatch):
    monkeypatch.setitem(sys.modules, "sherpa_onnx", None)  # так Python отвечает ImportError

    assert "sherpa_onnx" in voice_model.activate(write_profile())
    assert voice_model.active().name == voice_model.RESEMBLYZER


def test_refusal_after_a_working_model_does_not_keep_the_old_one(write_profile, monkeypatch, tmp_path):
    monkeypatch.setitem(sys.modules, "sherpa_onnx", _fake_sherpa(_axis(2)))
    assert voice_model.activate(write_profile()) == ""

    assert voice_model.activate(str(tmp_path / "нет.json"))
    assert voice_model.active().name == voice_model.RESEMBLYZER, "что в журнале, то и работает"


# ── Сравнение векторов ────────────────────────────────────────────────────────


def _profile(mean=None, share: float = 0.4) -> voice_model.VoiceProfile:
    mean = np.zeros(DIM) if mean is None else np.asarray(mean, dtype=np.float64)
    return voice_model.VoiceProfile(
        name="test", weights="", shift=share * mean, scale=((0.56, 0.72), (0.62, 0.80), (1.0, 1.0))
    )


@pytest.mark.parametrize(
    ("cosine", "expected"),
    [(1.0, 1.0), (0.81, 0.90), (0.62, 0.80), (0.59, 0.76), (0.56, 0.72), (0.5075, 0.65), (0.02, 0.0)],
)
def test_scale_puts_the_model_on_the_node_thresholds(cosine, expected):
    assert _profile().to_node_scale(cosine) == pytest.approx(expected)


def test_scale_never_leaves_the_cosine_range_and_never_turns_back():
    values = [_profile().to_node_scale(cosine) for cosine in np.linspace(-1.0, 1.0, 201)]

    assert values[0] == -1.0 and values[-1] == 1.0
    assert all(left <= right for left, right in zip(values, values[1:])), "порядок кандидатов шкала не меняет"


def test_same_vector_is_one_whatever_the_microphone_mean():
    mean = 0.5 * _axis(0)
    assert _profile(mean).similarity(_axis(1), 7.0 * _axis(1)) == pytest.approx(1.0)


def test_microphone_mean_no_longer_makes_strangers_alike():
    """Общая составляющая микрофона есть в обоих голосах; без неё чужие расходятся, а свой остаётся своим."""
    microphone = _axis(0)
    stranger_a = 0.7 * microphone + 0.7 * _axis(1)
    stranger_b = 0.7 * microphone + 0.7 * _axis(2)
    raw, corrected = _profile(microphone, share=0.0), _profile(microphone, share=0.4)

    assert corrected.similarity(stranger_a, stranger_b) < raw.similarity(stranger_a, stranger_b) - 0.2
    assert corrected.similarity(stranger_a, stranger_a) == pytest.approx(1.0)


# ── Профиль, который едет на робота ───────────────────────────────────────────


def _yaml_number(key: str) -> float:
    return float(re.search(rf"^\s*{key}:\s*([\d.]+)", _NODE_YAML.read_text(encoding="utf-8"), re.M).group(1))


def test_shipped_profile_loads():
    profile = voice_model.load_profile(str(_SHIPPED_PROFILE))

    assert profile.name == "campplus-zh-en-advanced"
    assert profile.weights.startswith("/models/") and profile.weights.endswith(".onnx")
    assert profile.shift.size == 192
    assert 0.0 < np.linalg.norm(profile.shift) < 0.4, "вычитается доля среднего единичных векторов, не всё среднее"


def test_shipped_scale_is_measured_for_the_thresholds_in_the_yaml():
    """0,56 и 0,62 меряли под пороги «узнан» и «назвать по имени». Сменили порог — шкалу надо перемерить."""
    profile = voice_model.load_profile(str(_SHIPPED_PROFILE))

    assert profile.scale[0] == (0.56, _yaml_number("identify_threshold"))
    assert profile.scale[1] == (0.62, _yaml_number("name_confidence_band_high"))


def test_node_config_points_at_the_shipped_profile():
    """``/config`` в контейнере — ``docker/sound/config``: имя файла в YAML и в репозитории одно."""
    path = re.search(r'voice_model_profile:\s*"([^"]+)"', _NODE_YAML.read_text(encoding="utf-8")).group(1)

    assert path == f"/config/voice_assistant/{_SHIPPED_PROFILE.name}"
