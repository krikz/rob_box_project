"""Крики режима «отвечай звуками» (ADR-0175 §1.2) лежат в звуковом пакете репо, и на них указывает живой yaml.

Тест звукового узла (``rob_box_voice/test``) в CI видит только установленный пакет без корня репо
(``test_ws/src``), поэтому наличие файлов и путь в yaml держим здесь, где корень репо есть.
Кому какой крик, здесь не проверяется.
"""

from __future__ import annotations

import array
import json
import math
import wave
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
CLIP_DIR = REPO / "sound_pack" / "sound_answer"
LIVE = REPO / "docker/sound/config/voice_assistant"
MANIFEST = REPO / "src/rob_box_voice/config/sound_answer_manifest.json"
IDS = ("bird", "seal", "elephant", "alligator", "growl")
LIVE_DIR = "/ws/sound_pack/sound_answer"


def _wav(path: Path):
    with wave.open(str(path)) as handle:
        shape = (handle.getnchannels(), handle.getframerate(), handle.getsampwidth())
        return shape, array.array("h", handle.readframes(handle.getnframes()))


def _level_above(samples, rate: int, cut_hz: float) -> float:
    """Громкость (дБ от полной шкалы) того, что выше ``cut_hz``: три простых среза подряд. Низов маленький динамик
    робота не играет."""
    keep = 1 / (1 + 2 * math.pi * cut_hz / rate)
    line = [sample / 32768 for sample in samples]
    for _pole in range(3):
        before, level, passed = 0.0, 0.0, []
        for sample in line:
            level = keep * (level + sample - before)
            before = sample
            passed.append(level)
        line = passed
    return 10 * math.log10(sum(sample * sample for sample in line) / len(line) + 1e-12)


def test_five_cries_are_short_16khz_mono():
    missing = [name for name in IDS if not (CLIP_DIR / f"{name}.wav").is_file()]
    assert missing == [], f"нет криков: {missing}"
    for name in IDS:
        shape, samples = _wav(CLIP_DIR / f"{name}.wav")
        assert shape == (1, 16000, 2), name
        assert 0.3 <= len(samples) / 16000 < 1.0, f"{name}: {len(samples) / 16000:.3f} с"


def test_every_cry_is_heard_from_a_small_speaker():
    """До 27.12 «да» звучало гулом 90 Гц: файл громкий, а из динамика робота почти ничего."""
    levels = {name: _level_above(_wav(CLIP_DIR / f"{name}.wav")[1], 16000, 300.0) for name in IDS}
    assert min(levels.values()) > -26, levels
    assert max(levels.values()) - min(levels.values()) < 8, levels


def test_live_yaml_points_at_the_mounted_clip_dir():
    """Launch читает /config/voice_assistant, а это смонтированный docker/sound/config."""
    assert CLIP_DIR.is_dir()
    for name in ("dialog_node.yaml", "sound_node.yaml"):
        body = yaml.safe_load((LIVE / name).read_text(encoding="utf-8"))
        params = body[name.replace(".yaml", "")]["ros__parameters"]
        assert params["sound_answer_clip_dir"] == LIVE_DIR


def test_names_match_the_manifest():
    clips = {row["id"]: row["file"] for row in json.loads(MANIFEST.read_text(encoding="utf-8"))["clips"]}
    assert clips == {name: f"{name}.wav" for name in IDS}
