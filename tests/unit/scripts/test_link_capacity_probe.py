"""scripts/diagnostics/link_capacity_probe.py: проба потолка TCP-пути считает байты и время верно (#5711).

Проба на роботе 13.12.2026 дала 36 Мбит/с с робота и 66 Мбит/с обратно; по этим числам решали, где узкое место.
Тесты гоняют оба направления на петле (127.0.0.1): отданное равно принятому, секунды без данных в отчёте видны,
отсутствие `ss` пробу не срывает. Сеть площадки и робот здесь не нужны.
"""

from __future__ import annotations

import importlib.util
import socket
import sys
import threading
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[3] / "scripts" / "diagnostics" / "link_capacity_probe.py"
spec = importlib.util.spec_from_file_location("link_capacity_probe", SCRIPT)
probe = importlib.util.module_from_spec(spec)
sys.modules["link_capacity_probe"] = probe  # dataclass ищет модуль класса по имени
spec.loader.exec_module(probe)


@pytest.fixture
def socket_filters(monkeypatch):
    """Вместо `ss` — запись фильтра, с которым проба спросила состояние сокета."""
    asked: list[str] = []

    def fake_socket_state(socket_filter: str) -> str:
        asked.append(socket_filter)
        return "cwnd:20 retrans:0/470 data_segs_out:19938"

    monkeypatch.setattr(probe, "socket_state", fake_socket_state)
    return asked


def free_port() -> int:
    server = probe.listen(0)
    port = server.getsockname()[1]
    server.close()
    return port


def test_megabits_counts_bits_per_second_in_millions():
    assert probe.megabits(1_250_000, 1.0) == pytest.approx(10.0)
    assert probe.megabits(30_309_976, 12.12) == pytest.approx(20.0, abs=0.01)  # проба с робота 13.12.2026
    assert probe.megabits(5, 0.0) == 0.0


def test_sender_and_receiver_agree_on_byte_count(socket_filters):
    server = probe.listen(0)
    port = server.getsockname()[1]
    box = {}

    def serve():
        box["received"] = probe.receive(*probe.accept_one(server, 5.0))

    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    connection = socket.create_connection(("127.0.0.1", port), timeout=5.0)
    sent = probe.send_for(connection, 0.3, f"dport = :{port}")
    assert connection.fileno() == -1  # передатчик закрыл сокет сам: приёмник считает до конца потока
    thread.join(10.0)
    received = box["received"]

    assert sent.total > 0
    assert received.total == sent.total
    assert sum(received.per_second.values()) == received.total
    assert received.peer == "127.0.0.1"
    assert 0.0 < received.elapsed < 5.0
    assert received.average() == pytest.approx(received.total * 8 / received.elapsed / 1e6)
    assert not received.timed_out


def test_reverse_direction_gives_the_same_count(socket_filters):
    """source/fetch: соединение открывает забирающий, данные идут к нему — так меряют путь к плате за NAT."""
    server = probe.listen(0)
    port = server.getsockname()[1]
    box = {}

    def serve():
        connection, _peer = probe.accept_one(server, 5.0)
        box["sent"] = probe.send_for(connection, 0.3, f"sport = :{port}")

    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    received = probe.receive(socket.create_connection(("127.0.0.1", port), timeout=5.0), "127.0.0.1")
    thread.join(10.0)

    assert box["sent"].total > 0
    assert received.total == box["sent"].total


def test_socket_state_is_read_once_and_reported(socket_filters):
    server = probe.listen(0)
    port = server.getsockname()[1]
    thread = threading.Thread(target=lambda: probe.receive(*probe.accept_one(server, 5.0)), daemon=True)
    thread.start()
    sent = probe.send_for(socket.create_connection(("127.0.0.1", port), timeout=5.0), 0.3, f"dport = :{port}")
    thread.join(10.0)

    assert socket_filters == [f"dport = :{port}"]
    assert sent.socket_state == "cwnd:20 retrans:0/470 data_segs_out:19938"
    assert sent.lines("send")[1] == "send: сокет на 0-й секунде: cwnd:20 retrans:0/470 data_segs_out:19938"


needs_linux = pytest.mark.skipif(not sys.platform.startswith("linux"), reason="SO_MAX_PACING_RATE есть только в Linux")


class RecordingSocket:
    """Вместо сокета: помнит, какие опции ему поставили."""

    def __init__(self):
        self.options = []

    def setsockopt(self, level, name, value):
        self.options.append((level, name, value))


def test_pace_sets_the_rate_in_bytes_per_second():
    connection = RecordingSocket()
    probe.pace(connection, 18.0)
    assert connection.options == [(socket.SOL_SOCKET, probe.SO_MAX_PACING_RATE, 2_250_000)]


def test_pace_of_zero_leaves_the_socket_alone():
    connection = RecordingSocket()
    probe.pace(connection, 0.0)
    assert connection.options == []


@needs_linux
def test_paced_sender_is_held_at_the_limit(socket_filters):
    """Ровная подача на петле: без неё здесь гигабиты, с ней приёмник видит заданные 40 Мбит/с."""
    server = probe.listen(0)
    port = server.getsockname()[1]
    box = {}
    thread = threading.Thread(
        target=lambda: box.update(received=probe.receive(*probe.accept_one(server, 5.0))), daemon=True
    )
    thread.start()
    connection = socket.create_connection(("127.0.0.1", port), timeout=5.0)
    probe.send_for(connection, 0.5, f"dport = :{port}", pace_mbit=40.0)
    thread.join(20.0)

    assert 20.0 <= box["received"].average() <= 52.0


def test_command_line_passes_the_pace_to_the_sender(socket_filters, monkeypatch, capsys):
    asked = []
    monkeypatch.setattr(probe, "pace", lambda _connection, megabits_per_second: asked.append(megabits_per_second))
    port = free_port()
    codes = {}
    sink = threading.Thread(
        target=lambda: codes.update(sink=probe.main(["sink", str(port), "--wait", "5"])), daemon=True
    )
    sink.start()
    codes["send"] = send_when_listening(["send", "127.0.0.1", str(port), "--seconds", "0.2", "--pace-mbit", "18"])
    sink.join(10.0)

    assert codes == {"sink": 0, "send": 0}
    assert asked == [18.0]
    assert "send: ровная подача, не быстрее 18 Мбит/с" in capsys.readouterr().out


def test_command_line_passes_the_pace_to_the_source(socket_filters, monkeypatch, capsys):
    asked = []
    monkeypatch.setattr(probe, "pace", lambda _connection, megabits_per_second: asked.append(megabits_per_second))
    port = free_port()
    codes = {}
    source = threading.Thread(
        target=lambda: codes.update(
            source=probe.main(["source", str(port), "--wait", "5", "--seconds", "0.2", "--pace-mbit", "12"])
        ),
        daemon=True,
    )
    source.start()
    codes["fetch"] = send_when_listening(["fetch", "127.0.0.1", str(port)])
    source.join(10.0)

    assert codes == {"source": 0, "fetch": 0}
    assert asked == [12.0]
    assert "source: ровная подача, не быстрее 12 Мбит/с" in capsys.readouterr().out


def test_accept_one_gives_up_and_closes_the_listener():
    server = probe.listen(0)
    assert probe.accept_one(server, 0.2) is None
    assert server.fileno() == -1


def test_report_shows_silent_seconds_too():
    """Секунда без данных — это заминка линка. В отчёте она должна стоять нулём, а не пропадать."""
    received = probe.Received(
        peer="192.168.2.121",
        started_at=0.0,
        total=3_000_000,
        elapsed=3.0,
        per_second={0: 1_250_000, 2: 1_750_000},
    )
    assert received.lines("sink") == [
        "sink: другая сторона 192.168.2.121, начало 1970-01-01T00:00:00Z, принято 3000000 байт за 3.00 с",
        "sink: секунда  0:   10.00 Мбит/с",
        "sink: секунда  1:    0.00 Мбит/с",
        "sink: секунда  2:   14.00 Мбит/с",
        "sink: среднее 8.00 Мбит/с",
    ]


def test_report_says_when_the_sender_went_silent():
    received = probe.Received(peer="10.1.1.10", started_at=0.0, timed_out=True)
    assert received.lines("fetch")[0] == "fetch: 15 с без данных, соединение закрыто"
    assert received.lines("fetch")[-1] == "fetch: среднее 0.00 Мбит/с"


def test_missing_ss_does_not_break_the_probe(monkeypatch):
    def no_ss(*_args, **_kwargs):
        raise FileNotFoundError("ss")

    monkeypatch.setattr(probe.subprocess, "run", no_ss)
    assert probe.socket_state("dport = :55001").startswith("ss недоступен")


def test_socket_state_joins_the_lines_after_the_header(monkeypatch):
    class Completed:
        stdout = (
            "State Recv-Q Send-Q Local Peer\nESTAB 0 335112 10.1.1.10:59294 192.168.2.122:55001\n\t cubic cwnd:20\n"
        )

    calls = []

    def fake_run(command, **_kwargs):
        calls.append(command)
        return Completed()

    monkeypatch.setattr(probe.subprocess, "run", fake_run)
    assert probe.socket_state("dport = :55001") == "ESTAB 0 335112 10.1.1.10:59294 192.168.2.122:55001 | cubic cwnd:20"
    assert calls == [["ss", "-tin", "dport = :55001"]]

    Completed.stdout = "State Recv-Q Send-Q Local Peer\n"
    assert probe.socket_state("dport = :55001") == "ss: сокет не найден"


def test_sink_without_a_sender_fails(capsys):
    assert probe.main(["sink", str(free_port()), "--wait", "0.2"]) == 1
    assert "sink: соединения не было" in capsys.readouterr().out


def test_source_without_a_fetcher_fails(capsys):
    assert probe.main(["source", str(free_port()), "--wait", "0.2", "--seconds", "0.2"]) == 1
    assert "source: соединения не было" in capsys.readouterr().out


def test_command_line_pair_send_and_sink(socket_filters, capsys):
    port = free_port()
    codes = {}
    sink = threading.Thread(
        target=lambda: codes.update(sink=probe.main(["sink", str(port), "--wait", "5"])), daemon=True
    )
    sink.start()
    codes["send"] = send_when_listening(["send", "127.0.0.1", str(port), "--seconds", "0.3"])
    sink.join(10.0)
    out = capsys.readouterr().out

    assert codes == {"sink": 0, "send": 0}
    assert socket_filters == [f"dport = :{port}"]
    assert "sink: другая сторона 127.0.0.1" in out
    assert "sink: среднее " in out
    assert "send: начало " in out


def test_command_line_pair_source_and_fetch(socket_filters, capsys):
    port = free_port()
    codes = {}
    source = threading.Thread(
        target=lambda: codes.update(source=probe.main(["source", str(port), "--wait", "5", "--seconds", "0.3"])),
        daemon=True,
    )
    source.start()
    codes["fetch"] = send_when_listening(["fetch", "127.0.0.1", str(port)])
    source.join(10.0)
    out = capsys.readouterr().out

    assert codes == {"source": 0, "fetch": 0}
    assert socket_filters == [f"sport = :{port}"]  # отдающий сервер ищет свой сокет по своему порту
    assert "fetch: другая сторона 127.0.0.1" in out
    assert "source: начало " in out


def send_when_listening(argv: list[str]) -> int:
    """Клиентская сторона запускается, когда сервер в соседнем потоке уже слушает: до 50 попыток по 0,05 с."""
    last_error: Exception | None = None
    for _attempt in range(50):
        try:
            return probe.main(argv)
        except ConnectionRefusedError as error:
            last_error = error
            threading.Event().wait(0.05)
    raise AssertionError(f"сервер пробы не начал слушать: {last_error}")
