"""Своё ухо робота (``core/own_ear.py``): счёт сети верен, имя слышно, а в тени оно никому не мешает.

Записи ``fixtures/own_ear`` озвучены MiniMax голосом, которого при обучении не было.
"""

from __future__ import annotations

import struct
import sys
import threading
import wave
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

_PACKAGE_ROOT = Path(__file__).resolve().parents[3]  # rob_box_voice/
sys.path.insert(0, str(_PACKAGE_ROOT))

from rob_box_voice.core import own_ear  # noqa: E402
from rob_box_voice.core.own_ear import NAME, Ear, Heard, Shadow, line, load, watch  # noqa: E402

FIXTURES = Path(__file__).resolve().parent / "fixtures" / "own_ear"
RATE = 16000


def _pcm(name):
    with wave.open(str(FIXTURES / f"{name}.wav"), "rb") as sound:
        assert (sound.getframerate(), sound.getnchannels(), sound.getsampwidth()) == (RATE, 1, 2)
        return sound.readframes(sound.getnframes())


# -- счёт --------------------------------------------------------------------------------------------------------------


def _weights(rng, classes=3, mels=8, fft=400, hop=160, frames=20, stem=4, blocks=((5, 1, 1), (6, 2, 1), (6, 1, 2))):
    """Маленькая сеть со случайными весами в формате ``KWS2`` и те же веса отдельно - для счёта в лоб."""
    parts = {"hann": np.hanning(fft), "bank": rng.uniform(0, 0.02, (fft // 2 + 1, mels)),
             "stem": rng.normal(0, 0.3, (stem, 25)), "stem_bias": rng.normal(0, 0.1, stem)}
    width = stem
    for number, (out, _stride, _spread) in enumerate(blocks):
        parts |= {f"deep{number}": rng.normal(0, 0.4, (width, 9)), f"deep_bias{number}": rng.normal(0, 0.1, width),
                  f"point{number}": rng.normal(0, 0.4, (out, width)), f"point_bias{number}": rng.normal(0, 0.1, out)}
        width = out
    parts |= {"head": rng.normal(0, 0.5, (classes, width)), "head_bias": rng.normal(0, 0.1, classes)}
    parts = {name: part.astype("<f4") for name, part in parts.items()}
    labels = "\n".join(["_тихо_", "robot", "stop"][:classes]).encode("utf-8")
    raw = b"KWS2" + struct.pack("<8i", classes, mels, fft, hop, frames, RATE, stem, len(blocks))
    raw += b"".join(struct.pack("<3i", *block) for block in blocks)
    raw += b"".join(part.tobytes() for part in parts.values())
    return raw + struct.pack("<i", len(labels)) + labels, parts, blocks


def _by_hand(parts, blocks, pcm, mels=8, fft=400, hop=160, frames=20):
    """Вероятности первого окна - циклами, как в ``kws_run.c`` колонки."""
    x = np.frombuffer(pcm, "<i2") / 32768.0
    mel = np.zeros((mels, frames))
    for t in range(frames):
        power = np.abs(np.fft.rfft(x[t * hop: t * hop + fft] * parts["hann"])) ** 2
        mel[:, t] = np.log(power @ parts["bank"] + 1e-6)
    mel -= mel.mean(axis=1, keepdims=True)

    def at(grid, row, column):
        inside = 0 <= row < grid.shape[0] and 0 <= column < grid.shape[1]
        return grid[row, column] if inside else 0.0

    high, wide = (mels + 1) // 2, (frames + 1) // 2
    maps = np.array([[[max(0.0, bias + sum(kernel[k] * at(mel, 2 * row + k // 5 - 2, 2 * column + k % 5 - 2)
                                           for k in range(25))) for column in range(wide)] for row in range(high)]
                     for kernel, bias in zip(parts["stem"], parts["stem_bias"])])
    for number, (_out, stride, spread) in enumerate(blocks):
        high, wide = (maps.shape[1] - 1) // stride + 1, (maps.shape[2] - 1) // stride + 1
        deep = np.array([[[max(0.0, bias + sum(
            kernel[k] * at(grid, row * stride + k // 3 - 1, column * stride + (k % 3 - 1) * spread) for k in range(9)))
            for column in range(wide)] for row in range(high)]
            for grid, kernel, bias in zip(maps, parts[f"deep{number}"], parts[f"deep_bias{number}"])])
        maps = np.maximum(np.einsum("oi,ihw->ohw", parts[f"point{number}"], deep)
                          + parts[f"point_bias{number}"][:, None, None], 0.0)
    logits = parts["head"] @ maps.mean(axis=(1, 2)) + parts["head_bias"]
    odds = np.exp(logits - logits.max())
    return odds / odds.sum()


def test_the_network_is_counted_like_the_loops_of_the_station():
    rng = np.random.default_rng(7)
    raw, parts, blocks = _weights(rng)
    pcm = (rng.standard_normal(RATE // 2) * 3000).astype("<i2").tobytes()
    ear = Ear(raw)
    first = ear._scores(ear._windows(ear._logmel(np.frombuffer(pcm, "<i2").astype(np.float32) / 32768.0)))[0]
    assert ear.labels == ["_тихо_", "robot", "stop"]
    np.testing.assert_allclose(first, _by_hand(parts, blocks, pcm), atol=1e-4)


def test_service_labels_stay_inside_and_a_short_phrase_is_not_an_error():
    raw, _parts, _blocks = _weights(np.random.default_rng(1))
    heard = Ear(raw).hear(b"\x01\x00" * 200)
    assert list(heard) == ["robot", "stop"] and all(0.0 <= found.score <= 1.0 for found in heard.values())


def test_foreign_file_is_refused():
    with pytest.raises(ValueError, match="KWS2"):
        Ear(b"RIFF....WAVE")


# -- веса из пакета ----------------------------------------------------------------------------------------------------


@pytest.fixture(scope="module")
def ear():
    return load()


@pytest.mark.parametrize("name,called", [("robot", True), ("robbox", True), ("rebyata", False), ("rabota", False)])
def test_the_name_is_heard_and_its_lookalikes_are_not(ear, name, called):
    score = ear.hear(_pcm(name))[NAME].score
    assert score >= 0.8 if called else score < 0.5, f"{name}: {score:.2f}"


def test_quiet_voice_is_the_same_name(ear):
    quiet = (np.frombuffer(_pcm("robot"), "<i2") * 0.25).astype("<i2").tobytes()
    assert ear.hear(quiet)[NAME].score >= 0.8


def test_noise_is_not_a_name(ear):
    noise = (np.random.default_rng(3).standard_normal(3 * RATE) * 500).astype("<i2").tobytes()
    assert ear.hear(noise)[NAME].score < 0.5 and ear.hear(bytes(2 * RATE))[NAME].score < 0.5


# -- в тени ------------------------------------------------------------------------------------------------------------


def _node(on):
    node = MagicMock()
    node.get_parameter.return_value = SimpleNamespace(value=on)
    return node


def test_shadow_is_off_until_the_config_says_so():
    node = _node(False)
    assert watch(node, object, 10) is None
    node.declare_parameter.assert_called_once_with("own_ear", False)
    node.create_subscription.assert_not_called()


def test_shadow_listens_to_the_phrases_of_the_microphone():
    node = _node(True)
    shadow = watch(node, bytes, "qos")
    node.create_subscription.assert_called_once_with(bytes, "/audio/speech_audio", shadow.on_speech, "qos")


def test_no_weights_is_a_warning_and_the_node_lives(monkeypatch):
    monkeypatch.setattr(own_ear, "load", MagicMock(side_effect=FileNotFoundError("robot_ear.bin")))
    node = _node(True)
    assert watch(node, bytes, 10) is None
    assert "robot_ear.bin" in node.get_logger.return_value.warning.call_args.args[0]
    node.create_subscription.assert_not_called()


def _finish(shadow):
    shadow._pool.shutdown(wait=True)


def test_every_phrase_leaves_one_line_with_its_id():
    log = MagicMock()
    pcm = b"\x05\x00" * RATE
    shadow = Shadow(SimpleNamespace(rate=RATE, hear=lambda sound: {"robot": Heard(0.973, 1.31)}), log)
    shadow.on_speech(SimpleNamespace(data=list(pcm)))
    _finish(shadow)
    [said] = [call.args[0] for call in log.info.call_args_list]
    assert said.startswith(f"👂 [ear] {own_ear.compute_utterance_id(pcm)} robot=0.97@1.3 | 1.00 с звука за ")


def test_a_broken_phrase_is_a_warning_and_the_next_one_is_heard():
    log, answers = MagicMock(), [ValueError("нечего слушать"), {"robot": Heard(0.1, 1.0)}]

    def hear(_sound):
        answer = answers.pop(0)
        if isinstance(answer, Exception):
            raise answer
        return answer

    shadow = Shadow(SimpleNamespace(rate=RATE, hear=hear), log)
    for _ in range(2):
        shadow.on_speech(SimpleNamespace(data=[1, 0]))
    _finish(shadow)
    assert "ValueError: нечего слушать" in log.warning.call_args.args[0] and log.info.call_count == 1


def test_ear_that_fell_behind_skips_phrases_instead_of_queueing_them():
    gate, heard = threading.Event(), []

    def hear(sound):
        gate.wait(timeout=5)
        heard.append(sound)
        return {}

    shadow = Shadow(SimpleNamespace(rate=RATE, hear=hear), MagicMock())
    for number in range(6):
        shadow.on_speech(SimpleNamespace(data=[number, 0]))
    gate.set()
    _finish(shadow)
    assert heard == [bytes([0, 0]), bytes([1, 0])]


def test_the_line_is_readable():
    said = line({"robot": Heard(0.9, 1.3), "stop": Heard(0.021, 2.0)}, "abc123", 4.57, 0.0384)
    assert said == "👂 [ear] abc123 robot=0.90@1.3 stop=0.02@2.0 | 4.57 с звука за 38 мс"
