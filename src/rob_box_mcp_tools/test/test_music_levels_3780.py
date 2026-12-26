"""Уровни музыки для эквалайзера на лице (#3780): шкала, разбор ответа сервера и лента на поддельном scsynth."""

import math
import re
import socket
import struct
import threading
from pathlib import Path

import pytest

from rob_box_mcp_tools.engine import music_levels as ml
from rob_box_mcp_tools.engine import renardo_adapter
from rob_box_mcp_tools.engine.renardo_runtime import osc_message

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[3]
QUIET = [0.0] * ml.BANDS
LOUD = [10 ** (db / 20) for db in (-6, -12, -18, -24, -29, -36, -42, -54)]


def levels_packet(values, bus=ml.LEVELS_BUS):
    return osc_message("/c_setn", bus, len(values), *[float(value) for value in values])


class Scsynth:
    """Звуковой сервер на UDP: помнит команды, на ``/c_getn`` отвечает уровнями, на прочее — как настоящий."""

    def __init__(self, levels=LOUD, has_synth=True):
        self.levels, self.has_synth, self.calls = levels, has_synth, []
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.bind(("127.0.0.1", 0))
        self.address = self._socket.getsockname()
        self._thread = threading.Thread(target=self._serve, daemon=True)
        self._thread.start()

    def _serve(self):
        while True:
            data, client = self._socket.recvfrom(4096)
            command, rest = renardo_adapter.split_osc_address(data)
            if command == "/quit":
                return
            self.calls.append((command, *renardo_adapter.decode_osc_args(rest)))
            if command == "/c_getn":
                self._socket.sendto(levels_packet(self.levels), client)
            elif command == "/n_free":
                self._socket.sendto(osc_message("/fail", "/n_free", "Node 998 not found"), client)
            elif command == "/s_new" and not self.has_synth:
                self._socket.sendto(osc_message("/fail", "/s_new", "SynthDef not found"), client)

    def close(self):
        """Дождаться, пока разобраны все команды, и закрыть порт."""
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as last:
            last.sendto(osc_message("/quit"), self.address)
        self._thread.join(timeout=10)
        self._socket.close()

    def asked(self, command):
        return [call for call in self.calls if call[0] == command]


@pytest.fixture(autouse=True)
def _quick(monkeypatch):
    """Те же шаги, но без ожиданий: первая же тишина — конец музыки."""
    for name, value in (("PERIOD_S", 0.0), ("REPLY_TIMEOUT_S", 0.5), ("TAIL_S", -1.0), ("MISSES_MAX", 2)):
        monkeypatch.setattr(ml, name, value)


def feed_for(address, answers, **options):
    """Лента, для которой музыка играет столько проверок, сколько в ``answers`` истинных; работает на месте, без потока."""
    frames, left = [], list(answers)
    options.setdefault("spawn", lambda run: run())
    return ml.LevelFeed(address, frames.append, playing=lambda: left.pop(0) if left else False, **options), frames


class Log:
    def __init__(self):
        self.lines = []

    def warning(self, line):
        self.lines.append(line)


@pytest.mark.parametrize("db, value", [(-80, 0), (-54, 0), (-42, 64), (-30, 128), (-18, 191), (-6, 255), (0, 255)])
def test_the_scale_is_decibels(db, value):
    assert ml.bars([10 ** (db / 20)]) == [value]


@pytest.mark.parametrize("broken", [0.0, -0.1, math.nan, math.inf, -math.inf])
def test_a_broken_number_is_silence(broken):
    assert ml.bars([broken, 1.0]) == [0, 255]


def test_only_our_buses_are_levels():
    assert ml.levels_in(levels_packet(QUIET)) == QUIET
    assert ml.levels_in(levels_packet(QUIET, bus=900)) is None  # чужие шины
    assert ml.levels_in(levels_packet(QUIET[:4])) is None
    assert ml.levels_in(levels_packet(QUIET)[:-6]) is None  # пакет обрезан
    assert ml.levels_in(osc_message("/fail", "/n_free", "Node 998 not found")) is None and ml.levels_in(b"") is None


def test_levels_flow_while_music_plays_and_end_with_zeros():
    server = Scsynth()
    feed, frames = feed_for(server.address, [True, True, True])

    feed.wake()

    server.close()
    assert frames[:-1] == [ml.bars(LOUD)] * (len(frames) - 1) and len(frames) >= 3
    assert frames[-1] == [0] * ml.BANDS
    assert server.asked("/s_new") == [("/s_new", "musiclevels", 998, 1, 0)]  # в хвост корня: за masterfilter
    assert server.calls[0] == ("/n_free", 998)  # измеритель прошлого процесса — долой


def test_silence_costs_nothing():
    server = Scsynth()
    feed, frames = feed_for(server.address, [False])

    feed.wake()

    server.close()
    assert frames == [] and server.calls == []


def test_a_track_that_started_during_the_goodbye_is_not_lost():
    """Лента увидела тишину, а трек встал, пока она прощалась: ``wake`` застал её ещё живой."""
    server = Scsynth()
    feed, frames = feed_for(server.address, [True, True, False, True, True])

    feed.wake()

    server.close()
    assert frames.count([0] * ml.BANDS) == 2 and len(server.asked("/s_new")) == 2
    assert server.calls.count(("/n_free", 998)) == 3  # первый запуск и конец каждой ленты


def test_one_feed_at_a_time():
    runs = []
    feed, _frames = feed_for(("127.0.0.1", 9), [True] * 5, spawn=runs.append)

    feed.wake()
    feed.wake()

    assert len(runs) == 1


def test_no_synth_on_the_server_is_said_once_per_track_and_nothing_is_published():
    """Старый образ без ``musiclevels.scd``: музыка звучит, лицо живёт по доле такта."""
    server, log = Scsynth(has_synth=False), Log()
    feed, frames = feed_for(server.address, [True] * 3, logger=log)

    feed.wake()

    server.close()
    assert frames == [] and server.asked("/c_getn") == []
    assert len(log.lines) == 1 and "musiclevels" in log.lines[0]


def test_a_dead_server_does_not_hold_the_feed():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as closed:
        closed.bind(("127.0.0.1", 0))
        address = closed.getsockname()
    feed, frames = feed_for(address, [True] * 50)

    feed.wake()

    assert frames == [[0] * ml.BANDS]


def test_the_synthdef_and_the_reader_agree():
    folder = REPO / "docker/sound/voice_assistant"
    synthdef = (folder / "custom_synthdefs/musiclevels.scd").read_text(encoding="utf-8")
    assert f"SynthDef.new(\\{ml.LEVELS_SYNTH}," in synthdef and f"levelBus = {ml.LEVELS_BUS}," in synthdef
    (bands,) = re.findall(r"\[([\d, ]+)\]\.collect", synthdef)
    assert len(bands.split(",")) == ml.BANDS
    preload = re.search(r"var customSynths = \[(.*?)\];", (folder / "foxdot_init.sc").read_text(encoding="utf-8"), re.S)
    assert f'"{ml.LEVELS_SYNTH}"' in preload.group(1)


def test_float_packing_is_big_endian_like_the_server():
    assert levels_packet([1.0] * ml.BANDS).endswith(struct.pack(">f", 1.0))
