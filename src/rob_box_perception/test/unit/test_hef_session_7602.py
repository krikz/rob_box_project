"""Модель на ускорителе (#7602): открывается при первом счёте, после обрыва — заново. ``hailo_platform`` поддельный."""

from __future__ import annotations

import sys
import types

import numpy as np
import pytest

from rob_box_perception import hef_session
from rob_box_perception.hef_session import HefSession

ABORT = "HAILO_STREAM_ABORT(63)"


class Port:
    def __init__(self, shape):
        self.shape, self.format, self.buffer = shape, None, None

    def set_format_type(self, kind):
        self.format = kind

    def set_buffer(self, buffer):
        self.buffer = buffer

    def get_buffer(self):
        return self.buffer


class Hailo:
    """Модель с входом 4×4×3 и двумя таблицами. Что было с ней — в ``said``, поломки — в ``trouble``."""

    input_names, output_names = ["in"], ["boxes", "scores"]

    def __init__(self):
        self.said, self.trouble = [], []
        self.ports = {"in": Port((4, 4, 3)), "boxes": Port((2, 2, 4)), "scores": Port((2, 2, 1))}

    def _step(self, name):
        self.said.append(name)
        if self.trouble and self.trouble[0][0] == name:
            raise self.trouble.pop(0)[1]

    def create_infer_model(self, path):
        self._step("open")
        return self

    def set_batch_size(self, count):
        assert count == 1

    def input(self, name="in"):
        return self.ports[name]

    def output(self, name):
        return self.ports[name]

    def configure(self):
        return self

    def create_bindings(self, input_buffers, output_buffers):
        for name, buffer in {**input_buffers, **output_buffers}.items():
            assert buffer.shape == self.ports[name].shape
            self.ports[name].buffer = buffer
        return self

    def activate(self):
        self._step("activate")

    def run(self, bindings, timeout):
        self._step("run")
        self.ports["boxes"].buffer[...] = self.ports["in"].buffer.sum()
        self.ports["scores"].buffer[...] = 0.5


@pytest.fixture
def hailo(monkeypatch):
    fake = Hailo()
    library = types.ModuleType("hailo_platform")
    library.FormatType = types.SimpleNamespace(UINT8="uint8", FLOAT32="float32")
    monkeypatch.setitem(sys.modules, "hailo_platform", library)
    monkeypatch.setattr(hef_session, "open_device", lambda: types.SimpleNamespace(vdevice=fake, must_activate=False))
    return fake


@pytest.fixture
def hef(tmp_path):
    path = tmp_path / "model.hef"
    path.write_bytes(b"hef")
    return str(path)


PICTURE = np.ones((4, 4, 3), np.uint8)


def test_a_frame_gives_raw_tables(hailo, hef):
    session = HefSession(hef)
    assert hailo.said == [], "пока не считаем, ускоритель не трогаем"
    boxes, scores = session.run(PICTURE)
    assert boxes.shape == (2, 2, 4) and boxes.dtype == np.float32 and (boxes == 48).all()
    assert (scores == 0.5).all()
    assert (hailo.ports["in"].format, hailo.ports["boxes"].format) == ("uint8", "float32")
    session.run(PICTURE)
    assert hailo.said == ["open", "run", "run"], "открываем один раз; под службой activate() запрещён"


def test_alone_with_the_chip_the_model_is_activated(hailo, hef, monkeypatch):
    monkeypatch.setattr(hef_session, "open_device", lambda: types.SimpleNamespace(vdevice=hailo, must_activate=True))
    HefSession(hef).run(PICTURE)
    assert hailo.said == ["open", "activate", "run"]


def test_no_file_is_said_once_and_for_all(hailo, tmp_path):
    session = HefSession(str(tmp_path / "absent.hef"))
    for _ in range(2):
        with pytest.raises(FileNotFoundError, match="Ресурсный пак"):
            session.run(PICTURE)
    assert hailo.said == []


def test_a_model_that_did_not_open_is_not_tried_again(hailo, hef):
    hailo.trouble = [("open", RuntimeError("HAILO_OUT_OF_PHYSICAL_DEVICES(74)"))]
    session = HefSession(hef)
    for _ in range(3):
        with pytest.raises(RuntimeError, match="PHYSICAL_DEVICES"):
            session.run(PICTURE)
    assert hailo.said == ["open"]


def test_after_an_abort_the_model_opens_again_at_once(hailo, hef):
    session = HefSession(hef)
    session.run(PICTURE)
    hailo.trouble = [("run", RuntimeError(ABORT))]
    with pytest.raises(RuntimeError, match="кадр не посчитан"):
        session.run(PICTURE)
    session.run(PICTURE)
    assert hailo.said == ["open", "run", "run", "open", "run"]


def test_a_model_that_does_not_come_back_is_tried_more_and_more_rarely(hailo, hef):
    now = [100.0]
    session = HefSession(hef, clock=lambda: now[0])
    session.run(PICTURE)
    lost = RuntimeError("службы ещё нет")
    hailo.trouble = [("run", RuntimeError(ABORT)), ("open", lost), ("open", lost)]
    tried = []
    for tick in range(20):  # кадр раз в 0,1 с
        now[0] = 100.0 + tick / 10
        before = hailo.said.count("open")
        try:
            session.run(PICTURE)
        except RuntimeError:
            pass
        if hailo.said.count("open") > before:
            tried.append(tick / 10)
    assert tried == pytest.approx([0.1, 0.6, 1.6]), "сразу, через полсекунды, через секунду"
    assert hailo.said[-1] == "run", "и снова считает"


def test_an_ordinary_failure_keeps_the_model(hailo, hef):
    """Не обрыв: модель жива, следующий кадр считается без открытия заново."""
    session = HefSession(hef)
    session.run(PICTURE)
    hailo.trouble = [("run", RuntimeError("HAILO_TIMEOUT(4)"))]
    with pytest.raises(RuntimeError, match="HAILO_TIMEOUT"):
        session.run(PICTURE)
    session.run(PICTURE)
    assert hailo.said.count("open") == 1
