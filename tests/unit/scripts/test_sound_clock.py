"""scripts/diagnostics/sound_clock.py — часы робота внутри записи звука: щелчки scsynth и разбор записи по ним."""

from __future__ import annotations

import importlib.util
import json
import struct
import sys
import wave
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[3]
RATE = 48000
#: Начало записи по часам робота и ход звуковой карты: она спешит на 40 миллионных.
ORIGIN, CARD = 1798575165.92, 1.0 + 40e-6
MOMENTS = [ORIGIN + 1.3 + number * 0.9137 for number in range(8)]


@pytest.fixture(scope="module")
def tool():
    spec = importlib.util.spec_from_file_location("sound_clock_under_test", REPO / "scripts/diagnostics/sound_clock.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def second_of(moment: float) -> float:
    """Секунда записи, в которую попадает момент по часам робота."""
    return (moment - ORIGIN) * CARD


def put(sound: np.ndarray, moment: float, burst: np.ndarray) -> None:
    first = int(round(second_of(moment) * RATE))
    sound[first: first + burst.size] += burst[: max(0, sound.size - first)]


def recording(clicks, beats=(), seconds=10.0) -> np.ndarray:
    """Мастерская: гул, тихий шум, щелчки и хэты."""
    noise = np.random.default_rng(3)
    at = np.arange(int(seconds * RATE)) / RATE
    sound = 400 * np.sin(2 * np.pi * 180 * at) + noise.normal(0, 20, at.size)
    tail = np.arange(int(0.02 * RATE)) / RATE
    click = 2500 * np.sin(2 * np.pi * 6200 * tail) * np.linspace(1, 0, tail.size)
    for moment in clicks:
        put(sound, moment, click)
    hiss = np.convolve(noise.normal(0, 1, tail.size), [1, -1], "same")
    hat = hiss * np.sin(2 * np.pi * 4200 * tail) * np.exp(-tail / 4e-3)
    for moment in beats:
        put(sound, moment, 3000 * hat)
    return np.clip(sound, -32000, 32000).astype(np.float32)


def test_the_time_of_the_robot_comes_back_from_the_clicks(tool):
    sound = recording([moment - tool.HEARD_EARLY_S for moment in MOMENTS])
    axis = tool.axis_of(tool.click_starts(sound, RATE), MOMENTS)
    assert axis.clicks == len(MOMENTS) and axis.worst_ms < 0.3
    for moment in (ORIGIN + 0.5, ORIGIN + 9.0):                       # и за краем щелчков
        assert axis.at(second_of(moment)) == pytest.approx(moment, abs=5e-4)


def test_beats_are_told_against_the_clock_of_the_robot(tool):
    beat_at, early = ORIGIN + 1.0, 0.024
    beats = [beat_at - early + number * 0.5 for number in range(17)]
    sound = recording([moment - tool.HEARD_EARLY_S for moment in MOMENTS], beats)
    axis = tool.axis_of(tool.click_starts(sound, RATE), MOMENTS)
    count, middle, spread = tool.cluster(tool.beat_errors(sound, RATE, axis, beat_at, 120.0, 3000, 5500))
    assert count >= 14 and middle == pytest.approx(-1000 * early, abs=2.0) and spread < 2.0


def test_a_recording_without_clicks_is_refused(tool):
    with pytest.raises(SystemExit, match="щелчков"):
        tool.axis_of(tool.click_starts(recording([]), RATE), MOMENTS)


def test_the_report_reads_a_stereo_file(tool, tmp_path, capsys):
    sound = recording([moment - tool.HEARD_EARLY_S for moment in MOMENTS]).astype("<i2")
    with wave.open(str(tmp_path / "sound.wav"), "wb") as out:
        out.setparams((2, 2, RATE, 0, "NONE", ""))
        out.writeframes(np.repeat(sound, 2).tobytes())
    (tmp_path / "clicks.json").write_text(json.dumps({"moments": MOMENTS}), encoding="utf-8")
    tool.main(["axis", str(tmp_path / "sound.wav"), str(tmp_path / "clicks.json")])
    assert f"щелчков {len(MOMENTS)} из {len(MOMENTS)}" in capsys.readouterr().out


def test_a_click_goes_to_scsynth_half_a_second_before_its_moment(tool, monkeypatch, capsys):
    now, sent = [1000.0], []

    class Socket:
        def __init__(self, *_args):
            pass

        def __enter__(self):
            return self

        def __exit__(self, *_exc):
            return False

        def settimeout(self, _seconds):
            pass

        def sendto(self, body, address):
            sent.append((now[0], body, address))

        def recv(self, _size):
            return b"/done\0\0\0,s\0\0/d_recv\0"

    monkeypatch.setattr(tool.socket, "socket", Socket)
    monkeypatch.setattr(tool.time, "time", lambda: now[0])
    monkeypatch.setattr(tool.time, "sleep", lambda seconds: now.__setitem__(0, now[0] + seconds))
    tool.main(["clicks", "--count", "3"])
    moments = json.loads(capsys.readouterr().out)["moments"]
    assert sent[0][1].startswith(b"/d_recv\0") and b"SCgf" in sent[0][1] and sent[-1][1].startswith(b"/d_free\0")
    clicks = sent[1:-1]
    assert len(clicks) == len(moments) == 3 and {address for *_, address in sent} == {tool.SCSYNTH}
    for (sent_at, body, _), moment in zip(clicks, moments):
        stamp = struct.unpack(">Q", body[8:16])[0] / 2**32 - tool.NTP_EPOCH_S
        assert body.startswith(b"#bundle\0") and stamp == pytest.approx(moment, abs=1e-5)
        assert sent_at == pytest.approx(moment - tool.AHEAD_S)


def test_the_synthdef_is_what_scsynth_reads(tool):
    """Разбор по формату SynthDef 2: имя, константы, пять UGen, последний — ``OffsetOut`` на оба канала."""
    body = tool.click_def()
    assert body[:10] == b"SCgf" + struct.pack(">ih", 2, 1)
    at = 10

    def take(form):
        nonlocal at
        size = struct.calcsize(form)
        value = struct.unpack(form, body[at: at + size])
        at += size
        return value

    def name():
        (size,) = take(">b")
        return take(f">{size}s")[0].decode()

    assert name() == tool.CLICK
    (constants,) = take(">i")
    assert take(f">{constants}f")[0] == tool.CLICK_HZ
    assert take(">ii") == (0, 0)
    ugens = []
    for number in range(take(">i")[0]):
        title = name()
        rate, inputs, outputs, _special = take(">biih")
        for source, index in (take(">ii") for _ in range(inputs)):
            assert index < constants if source == -1 else source < number
        assert rate == 2 and take(f">{outputs}b") == (2,) * outputs
        ugens.append(title)
    assert ugens == ["SinOsc", "Line", "BinaryOpUGen", "BinaryOpUGen", "OffsetOut"]
    assert take(">h") == (0,) and at == len(body)
