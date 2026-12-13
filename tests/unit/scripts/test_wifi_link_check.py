"""scripts/diagnostics/wifi_link_check.py: сканирования эфира и задержка ответа шлюза сводятся в один вердикт (#5554).

Замер на сборочной машине площадки, 12.12.2026: окно «Настройки → Wi-Fi» запускало сканирование эфира раз в 15 с;
сканирование шло 4,8 с, ответы шлюза в это время приходили за 40–120 мс, вне его — за 2 мс. Три сканирования за 48 с,
111 медленных ответов из 949, все внутри сканирований. Тесты повторяют эту картину на собранном выводе ``ping -D``:
сеть, NetworkManager и ping здесь не нужны.
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[3] / "scripts" / "diagnostics" / "wifi_link_check.py"
spec = importlib.util.spec_from_file_location("wifi_link_check", SCRIPT)
check = importlib.util.module_from_spec(spec)
sys.modules["wifi_link_check"] = check  # dataclass ищет модуль класса по имени
spec.loader.exec_module(check)

START = 1797102000.0
# Сканирования из замера: всплеск медленных ответов и конец сканирования по NetworkManager, секунды от начала.
MEASURED_SCANS = [((4.15, 9.07), 9.07), ((19.13, 23.81), 23.83), ((34.11, 38.96), 38.97)]


def ping_output(
    seconds: float = 48.0,
    slow_windows: tuple[tuple[float, float], ...] = (),
    lost: tuple[int, ...] = (),
    summary: bool = True,
) -> str:
    """Вывод ``ping -D -i 0.05``: 2 мс вне окон; в окне каждый третий ответ медленный, 45–120 мс, как в замере."""
    lines = ["PING 192.168.2.1 (192.168.2.1) 56(84) bytes of data."]
    count = int(seconds / 0.05)
    for seq in range(1, count + 1):
        moment = (seq - 1) * 0.05
        if seq in lost:
            continue
        inside = any(first <= moment <= last for first, last in slow_windows)
        delay = 45.0 + (seq * 13) % 76 if inside and seq % 3 == 0 else 2.0 + (seq % 5) * 0.1
        lines.append(f"[{START + moment:.6f}] 64 bytes from 192.168.2.1: icmp_seq={seq} ttl=64 time={delay:.2f} ms")
    if summary:
        lines += ["", "--- 192.168.2.1 ping statistics ---"]
        lines.append(f"{count} packets transmitted, {count - len(lost)} received, 0% packet loss, time 47954ms")
    return "\n".join(lines) + "\n"


def measured_case() -> tuple[str, list[float]]:
    text = ping_output(slow_windows=tuple(window for window, _end in MEASURED_SCANS))
    return text, [START + end for _window, end in MEASURED_SCANS]


def test_scans_every_fifteen_seconds_fail_and_all_slow_answers_fall_into_them():
    text, scan_ends = measured_case()

    report = check.analyze(text, scan_ends)

    assert report.verdict == "FAIL"
    assert len(report.scans) == 3
    assert report.scan_period_s == pytest.approx(14.95, abs=0.2)
    assert report.slow > 90 and report.slow_in_scans == report.slow, "медленные ответы — только в сканирования"
    assert report.median_ms < 3.0 and report.p99_ms > 100.0
    assert len(report.bursts) == 3, "всплеск на сканирование"
    for (first, last, _count, _peak), ((window_first, window_last), scan_end) in zip(report.bursts, MEASURED_SCANS):
        assert window_first - 0.01 <= first <= window_first + 0.2
        assert window_last - 0.2 <= last <= window_last + 0.01
        assert abs(last - scan_end) < 0.3, "всплеск кончается вместе со сканированием"
    scans_reason = f"эфир сканировался во время замера: 3 раз, период {report.scan_period_s:.1f} с"
    assert scans_reason in report.reasons


def test_quiet_link_without_scans_passes():
    report = check.analyze(ping_output(), [])

    assert report.verdict == "PASS" and report.reasons == []
    assert (report.slow, report.slow_in_scans, report.bursts, report.scans) == (0, 0, [], [])
    assert report.answers == 960 and report.lost == 0
    assert report.max_ms < 3.0


def test_slow_answers_without_scans_fail_on_the_percentile_and_are_not_blamed_on_scans():
    """Помеха в эфире или чужая загрузка канала: отказ есть, но причина — не сканирование."""
    report = check.analyze(ping_output(slow_windows=((10.0, 16.0),)), [])

    assert report.verdict == "FAIL"
    assert report.slow > 30 and report.slow_in_scans == 0
    assert report.reasons == [f"99 % ответов медленнее 60 мс: {report.p99_ms:.0f} мс"]


def test_scan_before_or_after_the_measurement_is_not_counted():
    report = check.analyze(ping_output(), [START - 5.0, START + 60.0])

    assert report.scans == [] and report.verdict == "PASS"


def test_allowed_scans_and_percentile_limit_are_options():
    text, scan_ends = measured_case()

    report = check.analyze(text, scan_ends, allowed_scans=3, p99_limit_ms=500.0)

    assert report.verdict == "PASS" and len(report.scans) == 3


@pytest.mark.parametrize(
    "lost, expected_reason",
    [((55,), None), (tuple(range(100, 110)), "потеряно 10 из 960")],
    ids=["one-of-960", "ten-of-960"],
)
def test_loss_fails_only_above_the_limit(lost, expected_reason):
    """В замере потерян 1 пакет из 1185 — это не отказ; полпроцента и больше — отказ."""
    report = check.analyze(ping_output(lost=lost), [])

    assert report.lost == len(lost)
    assert report.reasons == ([expected_reason] if expected_reason else [])


def test_measurement_without_answers_gives_no_verdict():
    """Проверка, которая не смогла измерить, не отвечает PASS."""
    assert check.analyze("ping: cannot flood; minimal interval allowed for user is 200ms\n", []) is None


def test_ping_lines_of_the_site_machine_are_read():
    text = (
        "PING 192.168.2.1 (192.168.2.1) 56(84) bytes of data.\n"
        "[1797104910.162660] 64 bytes from 192.168.2.1: icmp_seq=1 ttl=64 time=1.70 ms\n"
        "[1797104910.213733] 64 bytes from 192.168.2.1: icmp_seq=2 ttl=64 time=120 ms\n"
        "\n--- 192.168.2.1 ping statistics ---\n"
        "1185 packets transmitted, 1184 received, 0.0843882% packet loss, time 59954ms\n"
    )

    answers, sent = check.parse_ping(text)

    assert answers == [(1797104910.162660, 1.70), (1797104910.213733, 120.0)]
    assert sent == 1185


@pytest.mark.parametrize(
    "text, expected",
    [
        ("x 3362459692\n", 3362459692),
        (
            "method return time=1797104910.393373 sender=:1.614793 -> destination=:1.1023381 serial=2584451\n"
            "   variant       int64 3362459692\n",
            3362459692,
        ),
        ("x -1\n", -1),
        ("Failed to get property LastScan: Unknown object\n", None),
        ("", None),
    ],
    ids=["busctl", "dbus-send", "never-scanned", "error", "empty"],
)
def test_last_scan_is_read_from_busctl_and_from_dbus_send(text, expected):
    assert check.parse_last_scan(text) == expected


def test_report_line_carries_the_numbers_and_names_who_asks_for_scans():
    text, scan_ends = measured_case()
    report = check.analyze(text, scan_ends)
    facts = {
        "device": "wlp59s0",
        "target": "192.168.2.1",
        "powersave": "on",
        "scan_requesters": "454358 gnome-control-center wifi",
    }

    rendered = check.render(report, facts)

    last = rendered.splitlines()[-1]
    assert last.startswith("wifi_link_check device=wlp59s0 target=192.168.2.1 answers=960 lost=0 median_ms=2.")
    counts = f"slow={report.slow} slow_in_scans={report.slow} scans=3 scan_period_s={report.scan_period_s:.1f}"
    assert f"{counts} stalls=0 stall_step_s=nan powersave=on verdict=FAIL" in last
    assert "сканирование просят процессы: 454358 gnome-control-center wifi" in rendered
    assert "закройте их и повторите замер" in rendered
    assert rendered.count("конец сканирования эфира") == 3


def test_quiet_report_does_not_blame_an_open_settings_window():
    """Окно настроек открыто, но сканирований за замер не было: совет закрыть его не печатается."""
    report = check.analyze(ping_output(), [])
    facts = {"device": "wlp59s0", "target": "192.168.2.1", "powersave": "off", "scan_requesters": "1 nm-applet"}

    rendered = check.render(report, facts)

    assert rendered.splitlines() == [rendered.splitlines()[-1]], "у чистого замера одна строка — итог"
    assert "scans=0 scan_period_s=nan stalls=0 stall_step_s=nan powersave=off verdict=PASS" in rendered


def test_many_single_slow_answers_do_not_flood_the_report():
    windows = tuple((second, second + 0.3) for second in range(1, 45, 2))
    report = check.analyze(ping_output(slow_windows=windows), [])

    rendered = check.render(report, {})

    assert len(report.bursts) > check.BURSTS_SHOWN
    assert rendered.count("всплеск медленных ответов") == check.BURSTS_SHOWN
    assert f"и ещё всплесков: {len(report.bursts) - check.BURSTS_SHOWN}" in rendered


# ── Чтение машины: команды подменены ─────────────────────────────────────────────────────────────────────────────


def fake_run(outputs: dict[str, str]):
    """Подмена check.run: вывод выбирается по первому слову команды; неизвестная команда — пустой вывод."""

    def run(command, timeout=10.0):
        return outputs.get(command[0], "")

    return run


def test_connected_wifi_device_is_found_and_colon_in_the_connection_name_survives(monkeypatch):
    listing = (
        "lo:loopback:connected (externally):lo:/org/freedesktop/NetworkManager/Devices/1\n"
        "wlp2s0:wifi:disconnected::/org/freedesktop/NetworkManager/Devices/4\n"
        "wlp59s0:wifi:connected:Site\\: 5G:/org/freedesktop/NetworkManager/Devices/12\n"
    )
    monkeypatch.setattr(check, "run", fake_run({"nmcli": listing}))

    assert check.wifi_device(None) == ("wlp59s0", "Site: 5G", "/org/freedesktop/NetworkManager/Devices/12")
    assert check.wifi_device("wlp2s0") is None, "названное устройство не подключено"


def test_gateway_of_the_device_is_taken_from_the_default_route(monkeypatch):
    routes = "default via 10.0.0.1 dev eth0 proto dhcp metric 100\ndefault via 192.168.2.1 dev wlp59s0 proto dhcp metric 600\n"
    monkeypatch.setattr(check, "run", fake_run({"ip": routes}))

    assert check.default_gateway("wlp59s0") == "192.168.2.1"
    assert check.default_gateway("wlan1") is None


@pytest.mark.parametrize(
    "own, conf, expected",
    [
        ("disable\n", "wifi.powersave = 3\n", "off"),
        ("3\n", "", "on"),
        ("default\n", "[connection]\nwifi.powersave = 3\n", "on"),
        ("default\n", "wifi.powersave = 3\n[connection]\nwifi.powersave = 2\n", "off"),
        ("default\n", "", "unknown"),
        ("", "", "unknown"),
    ],
    ids=["connection-off", "connection-on", "global-on", "later-file-wins", "nothing-set", "nmcli-silent"],
)
def test_powersave_is_the_connection_value_and_otherwise_the_global_one(monkeypatch, own, conf, expected):
    """На сборочной машине у соединения стояло default, а общий файл Ubuntu включал энергосбережение (3)."""
    monkeypatch.setattr(check, "run", fake_run({"nmcli": own, "sh": conf}))

    assert check.powersave("KRIKZ_WiFi 1") == expected


def test_machine_without_connected_wifi_is_exit_3(monkeypatch, capsys):
    monkeypatch.setattr(check, "run", fake_run({"nmcli": "eth0:ethernet:connected:Wired:/org/x/1\n"}))

    assert check.main([]) == 3
    err = capsys.readouterr().err
    assert "подключённого Wi-Fi под NetworkManager нет" in err
    assert "--target <шлюз площадки>" in err, "плате робота подсказан ключ"


def test_named_wifi_device_that_is_absent_is_exit_3_even_with_a_target(monkeypatch, capsys):
    monkeypatch.setattr(check, "run", fake_run({"nmcli": "eth0:ethernet:connected:Wired:/org/x/1\n"}))

    assert check.main(["--device", "wlan9", "--target", "192.168.2.1"]) == 3
    assert "подключённого Wi-Fi под NetworkManager нет" in capsys.readouterr().err


@pytest.mark.parametrize("scanning, expected_code", [(True, 2), (False, 0)], ids=["scans", "quiet"])
def test_exit_code_follows_the_verdict(monkeypatch, capsys, scanning, expected_code):
    text, scan_ends = measured_case() if scanning else (ping_output(), [])
    monkeypatch.setattr(check, "wifi_device", lambda wanted: ("wlp59s0", "KRIKZ_WiFi 1", "/org/x/12"))
    monkeypatch.setattr(check, "default_gateway", lambda device: "192.168.2.1")
    monkeypatch.setattr(check, "measure", lambda path, target, seconds: (text, scan_ends))
    monkeypatch.setattr(check, "powersave", lambda connection: "on")
    monkeypatch.setattr(check, "run", fake_run({"pgrep": "454358 gnome-control-center wifi\n"}))
    monkeypatch.setattr(check.shutil, "which", lambda name: f"/usr/bin/{name}")

    assert check.main(["--seconds", "48"]) == expected_code
    out = capsys.readouterr().out
    assert out.rstrip().endswith("verdict=FAIL" if scanning else "verdict=PASS")


def test_silent_gateway_is_exit_3_and_shows_what_ping_said(monkeypatch, capsys):
    refused = "ping: cannot flood; minimal interval allowed for user is 200ms\n"
    monkeypatch.setattr(check, "wifi_device", lambda wanted: ("wlp59s0", "KRIKZ_WiFi 1", "/org/x/12"))
    monkeypatch.setattr(check, "default_gateway", lambda device: "192.168.2.1")
    monkeypatch.setattr(check, "measure", lambda path, target, seconds: (refused, []))
    monkeypatch.setattr(check.shutil, "which", lambda name: f"/usr/bin/{name}")

    assert check.main([]) == 3
    err = capsys.readouterr().err
    assert "не ответил ни разу" in err and "minimal interval allowed" in err


# ── Заминки: выход робота в сеть площадки, 13.12.2026 ────────────────────────────────────────────────────────────
#
# Точка доступа площадки мерила эфир в фоне и уходила с рабочего канала каждые 10,5 или 13,8 с. У роутера робота связь
# молчала 0,52–0,56 с: пакеты, отправленные в заминку, приходили пачкой после неё (ответ до 0,5 с), один терялся.
# Замер с Sound Pi на шлюз площадки, 370 с: 32 заминки, шаги только 10,5 и 13,8 с.

#: Начала заминок из замера, секунды: четыре шага по 10,5 с, затем шаги по 13,8 с.
UPLINK_STALLS = (5.3, 15.8, 26.4, 36.9, 47.5, 61.3, 75.1, 88.9)


def uplink_output(seconds: float, stalls: tuple[float, ...]) -> str:
    """Вывод ``ping -D -i 0.05`` на пути с заминками: 1,5 мс вне заминки; в заминке первый пакет теряется, следующие
    восемь приходят пачкой — ответ 480 мс у первого и на 50 мс меньше у каждого следующего."""
    lines = ["PING 192.168.2.1 (192.168.2.1) 56(84) bytes of data."]
    count = int(seconds / 0.05)
    received = 0
    for seq in range(1, count + 1):
        moment = (seq - 1) * 0.05
        place = next((round((moment - first) / 0.05) for first in stalls if 0 <= moment - first < 0.449), None)
        if place == 0:
            continue
        delay = 1.5 if place is None else 530.0 - 50.0 * place
        received += 1
        stamp = START + moment + delay / 1000
        lines.append(f"[{stamp:.6f}] 64 bytes from 192.168.2.1: icmp_seq={seq} ttl=63 time={delay:.2f} ms")
    lines += ["", "--- 192.168.2.1 ping statistics ---"]
    lines.append(f"{count} packets transmitted, {received} received, 0% packet loss, time {int(seconds * 1000)}ms")
    return "\n".join(lines) + "\n"


def test_robot_uplink_with_access_point_off_channel_visits_fails_on_stalls():
    report = check.analyze(uplink_output(45.0, UPLINK_STALLS), [])

    assert [round(first, 1) for first, _peak in report.stalls] == [5.8, 16.3, 26.9, 37.4]
    assert all(peak == pytest.approx(480.0) for _first, peak in report.stalls)
    assert report.stall_step_s == pytest.approx(10.5, abs=0.1) and report.stall_steps_alike == 3
    assert report.verdict == "FAIL"
    assert "заминки (ответ дольше 300 мс): 4 за 45 с" in report.reasons
    assert report.scans == [], "машина эфир не сканировала"


def test_stalls_with_an_even_step_are_named_as_an_access_point_schedule():
    report = check.analyze(uplink_output(45.0, UPLINK_STALLS), [])
    facts = {"device": "-", "target": "192.168.2.1", "powersave": "-", "scan_requesters": ""}

    rendered = check.render(report, facts)

    assert rendered.count("  заминка: ") == 4
    assert "заминки идут с ровным шагом 10.5 с (ровных шагов 3 из 3), эфир эта машина не сканировала" in rendered
    assert "так уходит с рабочего канала точка доступа" in rendered
    assert "docs/runbooks/quest-site-probe.md" in rendered
    last = rendered.splitlines()[-1]
    assert last.startswith("wifi_link_check device=- target=192.168.2.1 answers=896 lost=4 ")
    assert " stalls=4 stall_step_s=10.5 powersave=- verdict=FAIL" in last


def test_step_is_found_across_the_change_from_one_schedule_to_the_other():
    """Замер попал на смену обхода: шаги 10,5 с сменились шагами 13,8 с. Обычный шаг — тот, которых больше."""
    report = check.analyze(uplink_output(95.0, UPLINK_STALLS), [])

    assert len(report.stalls) == 8
    assert report.stall_step_s == pytest.approx(10.6, abs=0.1)
    assert report.stall_steps_alike == 4, "четыре шага по 10,5 с; три шага по 13,8 с в счёт не идут"


def test_stalls_without_a_rhythm_fail_but_are_not_blamed_on_the_access_point():
    report = check.analyze(uplink_output(45.0, (3.0, 9.0, 31.0, 34.0)), [])
    facts = {"device": "wlp59s0", "target": "192.168.2.1", "powersave": "off", "scan_requesters": ""}

    rendered = check.render(report, facts)

    assert len(report.stalls) == 4 and report.stall_steps_alike < check.REGULAR_STEPS
    assert report.verdict == "FAIL"
    assert "ровным шагом" not in rendered and "точка доступа" not in rendered


def test_two_stalls_are_not_yet_a_schedule():
    report = check.analyze(uplink_output(30.0, (5.0, 15.5)), [])
    facts = {"device": "-", "target": "192.168.2.1", "powersave": "-", "scan_requesters": ""}

    assert len(report.stalls) == 2 and report.stall_steps_alike == 1
    rendered = check.render(report, facts)
    assert "ровным шагом" not in rendered
    assert "заминок мало, чтобы судить о шаге: 2" in rendered


def test_one_stall_fails_unless_it_is_allowed():
    """Сборочная машина на радио 5 ГГц той же точки: одна долгая заминка за обход, раз в 180 с."""
    text = uplink_output(45.0, (13.9,))

    assert check.analyze(text, []).reasons == ["заминки (ответ дольше 300 мс): 1 за 45 с"]
    assert check.analyze(text, [], allowed_stalls=1).verdict == "PASS"


def test_too_few_stalls_to_show_a_step_ask_for_a_measurement_longer_than_the_access_point_cycle():
    """Радио 5 ГГц, замер 200 с: заминка одна. Шага по ней не видно - скрипт говорит, сколько мерить, чтобы увидеть."""
    report = check.analyze(uplink_output(200.0, (88.5,)), [])
    facts = {"device": "wlp59s0", "target": "192.168.2.1", "powersave": "off", "scan_requesters": ""}

    rendered = check.render(report, facts)

    assert report.reasons == ["заминки (ответ дольше 300 мс): 1 за 200 с"]
    assert "заминок мало, чтобы судить о шаге: 1" in rendered
    assert "на радио 5 ГГц заминка одна за 180 с" in rendered
    assert "--seconds 560" in rendered and "ровным шагом" not in rendered


def test_three_stalls_one_access_point_cycle_apart_show_the_step():
    """Тот же путь, замер 490 с (13.12.2026, 08:31Z): три заминки через 179,2 с - расписание; мерить дольше не просят."""
    report = check.analyze(uplink_output(490.0, (88.5, 267.7, 446.9)), [])
    facts = {"device": "wlp59s0", "target": "192.168.2.1", "powersave": "off", "scan_requesters": ""}

    rendered = check.render(report, facts)

    assert "заминки идут с ровным шагом 179.2 с (ровных шагов 2 из 2), эфир эта машина не сканировала" in rendered
    assert "заминок мало" not in rendered


def test_three_stalls_without_a_rhythm_are_enough_to_see_that_there_is_no_step():
    report = check.analyze(uplink_output(45.0, (3.0, 9.0, 31.0)), [])
    facts = {"device": "wlp59s0", "target": "192.168.2.1", "powersave": "off", "scan_requesters": ""}

    rendered = check.render(report, facts)

    assert len(report.stalls) == 3 and report.stall_steps_alike == 0
    assert "заминок мало" not in rendered and "ровным шагом" not in rendered


def test_access_point_cycle_is_not_named_without_stalls_or_when_the_machine_scanned():
    facts = {"device": "wlp59s0", "target": "192.168.2.1", "powersave": "off", "scan_requesters": ""}
    quiet = check.analyze(uplink_output(45.0, ()), [])
    scanned = check.analyze(uplink_output(45.0, (13.9,)), [START + 20.0])

    assert quiet.stalls == [] and "заминок мало" not in check.render(quiet, facts)
    assert len(scanned.stalls) == 1 and len(scanned.scans) == 1
    assert "заминок мало" not in check.render(scanned, facts), "заминка могла прийтись на сканирование самой машины"


def test_slow_answers_of_a_scan_are_not_stalls():
    """Сканирование эфира самой машиной: ответы 45–120 мс. Это медленные ответы, а не заминки."""
    text, scan_ends = measured_case()
    report = check.analyze(text, scan_ends)

    assert report.slow > 0 and report.stalls == []


def test_even_stalls_on_a_machine_that_scans_are_not_blamed_on_the_access_point():
    """Заминки с ровным шагом при сканированиях самой машины: сначала убирают сканирование, потом смотрят на точку."""
    report = check.analyze(uplink_output(45.0, UPLINK_STALLS), [START + 9.0, START + 24.0, START + 39.0])
    facts = {"device": "wlp59s0", "target": "192.168.2.1", "powersave": "off", "scan_requesters": "1 nm-applet"}

    rendered = check.render(report, facts)

    assert len(report.stalls) == 4 and len(report.scans) == 3
    assert "точка доступа" not in rendered
    assert "закройте их и повторите замер" in rendered


def test_board_on_a_wire_is_measured_against_the_named_target(monkeypatch, capsys):
    """Плата робота: Wi-Fi нет, цель названа ключом. Сканирования не читаются, вердикт — по ответам цели."""
    asked = []

    def measure(path, target, seconds):
        asked.append((path, target, seconds))
        return uplink_output(45.0, UPLINK_STALLS), []

    monkeypatch.setattr(check, "run", fake_run({"nmcli": "eth0:ethernet:connected:Wired:/org/x/1\n"}))
    monkeypatch.setattr(check, "measure", measure)
    monkeypatch.setattr(check.shutil, "which", lambda name: f"/usr/bin/{name}")

    assert check.main(["--target", "192.168.2.1"]) == 2
    assert asked == [(None, "192.168.2.1", 45)]
    last = capsys.readouterr().out.rstrip().splitlines()[-1]
    assert last.startswith("wifi_link_check device=- target=192.168.2.1 ")
    assert last.endswith("stalls=4 stall_step_s=10.5 powersave=- verdict=FAIL")


def test_quiet_wired_path_passes_and_allowed_stalls_is_an_option(monkeypatch, capsys):
    texts = [ping_output(), uplink_output(45.0, (13.9,))]
    monkeypatch.setattr(check, "run", fake_run({"nmcli": ""}))
    monkeypatch.setattr(check, "measure", lambda path, target, seconds: (texts.pop(0), []))
    monkeypatch.setattr(check.shutil, "which", lambda name: f"/usr/bin/{name}")

    assert check.main(["--target", "10.1.1.1"]) == 0
    assert check.main(["--target", "192.168.2.1", "--allow-stalls", "1"]) == 0
    assert capsys.readouterr().out.count("verdict=PASS") == 2


def test_measurement_without_wifi_never_asks_networkmanager(monkeypatch):
    class Ping:
        def __init__(self, command, **_kwargs):
            self.command, self.polls = command, 0

        def poll(self):
            self.polls += 1
            return None if self.polls < 2 else 0

    started = []

    def popen(command, **kwargs):
        started.append(command)
        return Ping(command, **kwargs)

    def forbidden(_path):
        raise AssertionError("у машины без Wi-Fi свойство LastScan не читается")

    monkeypatch.setattr(check.subprocess, "Popen", popen)
    monkeypatch.setattr(check, "last_scan", forbidden)
    monkeypatch.setattr(check.time, "sleep", lambda _seconds: None)

    assert check.measure(None, "192.168.2.1", 45) == ("", [])
    assert started == [["ping", "-D", "-i", "0.05", "-w", "45", "192.168.2.1"]]
