"""Своё распознавание (``core/own_stt.py``): фразу считает раз, облаку не мешает, замолчало оно - текст готов."""

from __future__ import annotations

import sys
import threading
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

_PACKAGE_ROOT = Path(__file__).resolve().parents[3]  # rob_box_voice/
sys.path.insert(0, str(_PACKAGE_ROOT))

from rob_box_voice.core import own_stt  # noqa: E402
from rob_box_voice.core.own_stt import NAME, OwnStt, adapter, beside, start  # noqa: E402

CLOCK, WEATHER = b"\x05\x00" * 16000, b"\x07\x00" * 8000


class Model:
    """Вместо GigaAM: слова по длине звука; ``gate`` держит счёт, пока тест не отпустит."""

    def __init__(self, words=None):
        self.words = words or {16000: "робот который час", 8000: "какая погода"}
        self.counted, self.gate = [], threading.Event()
        self.gate.set()

    def create_stream(self):
        stream = SimpleNamespace(result=SimpleNamespace(text=""))
        stream.accept_waveform = lambda rate, wave: setattr(stream, "wave", (rate, wave))
        return stream

    def decode_stream(self, stream):
        self.gate.wait(5)
        rate, wave = stream.wave
        self.counted.append((rate, len(wave), float(np.abs(wave).max())))
        stream.result.text = self.words[len(wave)] + " "


@pytest.fixture
def heard():
    made = []

    def make(model=None, open_model=None):
        own = OwnStt(MagicMock(), open_model or (lambda: model))
        made.append(own)
        return own

    yield make
    for own in made:
        own._pool.shutdown(wait=True)


def said(own):
    return [call.args[0] for call in own._log.info.call_args_list if "с звука за" in call.args[0]]


def node(own=None, on=True):
    robot = MagicMock(spec=["declare_parameter", "get_parameter", "get_logger"])
    robot.get_parameter.return_value = SimpleNamespace(value=on)
    robot._own_stt = own
    return robot


def test_a_phrase_is_counted_once_for_the_journal_and_for_the_chain(heard):
    model = Model()
    own = heard(model)
    beside(node(own), CLOCK)
    assert own.text(CLOCK) == own.text(CLOCK) == "робот который час"
    assert model.counted == [(16000, 16000, pytest.approx(5 / 32768))]


def test_the_journal_line_has_the_id_the_words_and_the_price(heard):
    own = heard(Model())
    own.text(CLOCK)
    [line] = said(own)
    assert line.startswith(f"👂 [own] {own_stt.compute_utterance_id(CLOCK)} 'робот который час' | 1.00 с звука за ")


def test_beside_the_cloud_nobody_waits_and_a_long_queue_is_skipped(heard):
    model = Model({16000: "а", 8000: "б", 4000: "в", 2000: "г"})
    model.gate.clear()
    own = heard(model)
    for phrase in (CLOCK, WEATHER, b"\x01\x00" * 4000):
        beside(node(own), phrase)
    waiting = own.hear(b"\x01\x00" * 2000)  # облако замолчало: эту фразу ждут, места в очереди хватит всегда
    model.gate.set()
    assert waiting.result(5) == "г" and [size for _rate, size, _peak in model.counted] == [16000, 8000, 2000]


def test_old_phrases_are_forgotten(heard):
    own = heard(Model({size: str(size) for size in range(1, 20)}))
    for size in range(1, 10):
        own.text(b"\x01\x00" * size)
    assert len(own._heard) == own_stt.KEEP


def test_empty_sound_is_no_words_and_not_a_crash(heard):
    model = Model()
    assert heard(model).text(b"") == "" and not model.counted


def test_a_broken_phrase_is_told_in_the_journal_and_the_next_one_is_heard(heard):
    own = heard(Model({8000: "какая погода"}))
    beside(node(own), CLOCK)
    assert own.text(WEATHER) == "какая погода"
    assert "не разобрал фразу: KeyError" in own._log.warning.call_args.args[0]


def test_no_model_is_a_warning_and_the_cloud_hears_alone(heard):
    own = heard(open_model=MagicMock(side_effect=FileNotFoundError("нет файла model.int8.onnx")))
    robot = node(own)
    assert own.loaded() is False and own.broken
    assert adapter(robot, MagicMock()) is None
    beside(robot, CLOCK)
    assert not own._heard and "нет файла model.int8.onnx" in own._log.warning.call_args.args[0]


def test_missing_files_are_named_before_the_package_is_asked(tmp_path):
    with pytest.raises(FileNotFoundError, match="model.int8.onnx"):
        own_stt._open(tmp_path)
    (tmp_path / own_stt.WEIGHTS).write_bytes(b"")
    with pytest.raises(FileNotFoundError, match="tokens.txt"):
        own_stt._open(tmp_path)


def test_the_chain_gets_a_provider_that_waits_for_the_model_outside_the_phrase(heard):
    own = heard(Model())
    make = MagicMock()
    assert adapter(node(own), make) is make.return_value
    make.assert_called_once_with(NAME, own.text, own.loaded)


def test_it_is_off_until_the_config_says_so_and_nodes_without_it_live():
    robot = node(on=False)
    assert start(robot) is None
    robot.declare_parameter.assert_called_once_with("own_stt", False)
    bare = SimpleNamespace()
    beside(bare, CLOCK)
    assert adapter(bare, MagicMock()) is None


def test_the_node_does_not_wait_for_the_model(monkeypatch):
    gate = threading.Event()
    monkeypatch.setattr(OwnStt.__init__, "__defaults__", (lambda: gate.wait(5) and Model(),))
    own = start(node())
    try:
        assert not own.broken and not own._model.done()
    finally:
        gate.set()
        own._pool.shutdown(wait=True)
