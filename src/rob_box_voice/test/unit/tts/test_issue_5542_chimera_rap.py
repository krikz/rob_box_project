"""Рэп голосом Химеры в такт (#5542, шаг 4): куплет из строк движок поёт по нотам, запись лежит на сетке тактов.

Движка в тестах нет: слоги отвечает подмена, а «спетая» строка — щелчок там, где у движка первая доля
(``VOICE_LEAD_S``). По щелчкам и видно, куда адаптер поставил строку.
"""

from __future__ import annotations

import io
import json
import os
import subprocess
import wave
from types import SimpleNamespace

import numpy as np
import pytest

from rob_box_dialog.knowledge import SPEECH_RELEASE_TAIL_S
from rob_box_music.render.chimera import VOICE_LEAD_S
from rob_box_voice.tts_providers import ChimeraTTSProvider
from rob_box_voice.tts_providers.chimera import SAMPLE_RATE, SPEECH_RATE
from rob_box_voice.tts_providers.chimera_verse import verse_lines, verse_seed

BAR_S = 240 / 90  # такт петли битбокса
VERSE = "Я робот под бит,\nМотор не молчит.\nКамера глядит,\nНикто тут не спит."
VOWELS = "аеёиоуыэюя"


def _syllables(line):
    """Слог на гласную, ударение — на последней: рифма мужская."""
    words = line.replace(",", " ").split()
    items = []
    for word in words:
        spots = [at for at, letter in enumerate(word.lower()) if letter in VOWELS]
        for index, at in enumerate(spots):
            last = index == len(spots) - 1
            items.append({"text": word[at], "onset": [{"ipa": "t"}], "coda": [], "wordEnd": last, "phraseEnd": False,
                          "nucleus": {"ipa": "a", "stress": int(last)}})
    if items:
        items[-1]["phraseEnd"] = True
    return items


class _Speaking(io.BytesIO):
    """Движок, читающий обычной речью: полсекунды звука в stdout."""

    def __init__(self):
        super().__init__(np.full(SAMPLE_RATE // 2, 0.3 * 32767).astype("<i2").tobytes())
        self.stdout, self.stderr = self, io.BytesIO()

    def wait(self):
        return 0

    def kill(self):
        pass


class _Engine:
    """Подмена CLI: слоги, речь (тон) и ноты (щелчок на первой доле, потом тихий тон на длину строки)."""

    def __init__(self, broken=False):
        self.calls, self.specs, self.broken = [], [], broken

    def __call__(self, command, capture_output=True, timeout=0.0):
        self.calls.append(command[1:])
        if command[1] == "syllables":
            return subprocess.CompletedProcess(command, 0, json.dumps(_syllables(command[2])).encode(), b"")
        assert command[2] == "notes"
        if self.broken:
            return subprocess.CompletedProcess(command, 1, b"", b"3 syllables for 4 notes")
        with open(command[3], encoding="utf-8") as spec:
            self.specs.append(json.load(spec))
        self._write(command[4], self._line(self.specs[-1]))
        return subprocess.CompletedProcess(command, 0, b"ok", b"")

    def popen(self, command, stdout, stderr):
        self.calls.append(command[1:])
        return _Speaking()

    @staticmethod
    def _line(spec):
        beats = sum(length for _midi, length in spec["notes"])
        sound = np.zeros(int((VOICE_LEAD_S + beats * 60 / spec["bpm"] + 0.2) * SAMPLE_RATE))
        first = int(VOICE_LEAD_S * SAMPLE_RATE)
        sound[first:-int(0.2 * SAMPLE_RATE)] = 0.05
        sound[first:first + 48] = 0.6
        return sound

    @staticmethod
    def _write(stem, sound):
        with wave.open(f"{stem}.wav", "wb") as handle:
            handle.setnchannels(1)
            handle.setsampwidth(2)
            handle.setframerate(SAMPLE_RATE)
            handle.writeframes((np.asarray(sound) * 32767).astype("<i2").tobytes())

    def verbs(self):
        return [" ".join(call[:2]) if call[0] == "render" else call[0] for call in self.calls]


def _provider(engine):
    log = SimpleNamespace(lines=[])
    log.info = log.warning = log.error = log.lines.append
    host = SimpleNamespace(refusal=lambda: "", binary_path=lambda: "chimera")
    return ChimeraTTSProvider(logger=log, host=host, run=engine, popen=engine.popen, warm=False), log


def _clicks(sound):
    """Секунды, на которых стоят щелчки."""
    loud = np.flatnonzero(np.abs(sound) > 0.5)
    return [float(at) / SPEECH_RATE for at in loud[np.diff(loud, prepend=-SPEECH_RATE) > SPEECH_RATE // 10]]


def test_every_line_enters_on_a_sixteenth_of_the_backing():
    engine = _Engine()
    provider, log = _provider(engine)
    sound = provider.verse_np(VERSE, BAR_S, voice="chimera_child")
    clicks = _clicks(sound)
    sixteenth = BAR_S / 16
    assert len(clicks) == 4 and [int(at / BAR_S + 0.25) for at in clicks] == [0, 1, 2, 3]
    for at in clicks:
        assert at / sixteenth == pytest.approx(round(at / sixteenth), abs=0.02)
    assert engine.verbs().count("syllables") == 4 and engine.verbs().count("render notes") == 4
    assert all(call[4] == "child" for call in engine.calls if call[:2] == ["render", "notes"])
    assert all(spec["bpm"] == pytest.approx(90.0) for spec in engine.specs)
    assert any("такт 2.67 с, строк 4, тактов 4" in line for line in log.lines)


def test_the_verse_leaves_the_speech_owner_time_before_the_next_bar():
    """Владелец речи отпускает реплику через ``SPEECH_RELEASE_TAIL_S``: длиннее запись — следующий куплет встал бы
    тактом позже, и в рэпе была бы дыра."""
    sound = _provider(_Engine())[0].verse_np(VERSE, BAR_S)
    assert len(sound) / SPEECH_RATE + SPEECH_RELEASE_TAIL_S < 4 * BAR_S
    assert sound.dtype == np.float32 and abs(float(sound[-1])) < 1e-3  # край без щелчка


@pytest.mark.parametrize("text, engine", [
    ("Я робот под бит.", _Engine()), ("Жил-был енот. Он любил печенье. Вот и всё.", _Engine()),
    (VERSE, _Engine(broken=True)),
])
def test_what_is_not_a_verse_or_was_not_sung_is_read_as_speech(text, engine):
    """Сказка под музыку тоже приходит с тактом подложки, но без строк: рэпом её читать нельзя. И движок, который строку
    не спел, не оставляет робота молчать."""
    provider, log = _provider(engine)
    sound = provider.verse_np(text, BAR_S)
    assert len(sound) == pytest.approx(SPEECH_RATE // 2, abs=160) and engine.verbs()[-1] == "render speech"
    assert any("без флоу" in line and "читаю речью" in line for line in log.lines)


def test_the_same_verse_is_sung_the_same_and_leaves_no_files(tmp_path, monkeypatch):
    monkeypatch.setenv("TMPDIR", str(tmp_path))
    monkeypatch.setattr("tempfile.tempdir", str(tmp_path))
    first, second = _Engine(), _Engine()
    for engine in (first, second):
        _provider(engine)[0].verse_np(VERSE, BAR_S)
    assert sorted(map(json.dumps, first.specs)) == sorted(map(json.dumps, second.specs))
    assert os.listdir(tmp_path) == []
    assert verse_seed(VERSE) == verse_seed(VERSE) != verse_seed(VERSE + "!")


def test_lines_of_a_verse():
    assert verse_lines(VERSE) == VERSE.split("\n")
    assert not any(map(verse_lines, ("одна строка", "раз. два. три.", "", "строка\n")))
