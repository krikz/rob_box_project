"""Проверка железа одной командой: разбор снимков плат и итог (без сети и ssh)."""

import copy
import importlib.util
import json
import struct
import sys
from pathlib import Path

import pytest

FOLDER = Path(__file__).resolve().parents[3] / "scripts" / "robot_dev"


def load(name):
    spec = importlib.util.spec_from_file_location(name, FOLDER / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module  # dataclass ищет свой модуль здесь
    spec.loader.exec_module(module)
    return module


check = load("hardware_check")
probe = load("hardware_probe")


def board(**more):
    return {"temp_c": 60.0, "fan_state": 2, "fan_state_max": 4, "fan_rpm": 5701, "under_voltage": False, **more}


def containers(*names):
    return [{"name": name, "state": "running", "health": "healthy"} for name in names]


#: Снимки живого робота 31.12.2026, список контейнеров сокращён.
ROBOT = {
    "main": {
        "health": {"board": board(), "containers": containers("nav2", "teleop"), "hil_locked": False},
        "supply_v": None, "disk_free_gb": 67.5, "disk_used": 0.406, "clock_synced": True, "wire_mbps": 1000,
        "usb": ["1a86:55d4", "1a86:55d3"], "pci": ["14e4:2712", "1de4:0001"], "lamp_line": False,
        "sensor_hub": False, "hub_words": [],
        "can": {"state": "ERROR-ACTIVE", "bitrate": 500000, "controllers": {
            "49": {"erpm": 0, "fet_c": 25.9, "volts": 41.5}, "81": {"erpm": 0, "fet_c": 25.8, "volts": 41.0},
            "124": {"erpm": 0, "fet_c": 26.3, "volts": 41.1}, "94": {"erpm": 0, "fet_c": 25.7, "volts": 41.3}}},
    },
    "vision": {
        "health": {"board": board(temp_c=65.5), "containers": containers("oak-d"), "hil_locked": False},
        "supply_v": 5.07, "disk_free_gb": 88.5, "disk_used": 0.237, "clock_synced": True, "wire_mbps": 1000,
        "usb": ["03e7:f63b", "32e4:9310"], "pci": ["14e4:2712", "1e60:2864"], "lamp_line": True,
        "sensor_hub": False, "hub_words": [], "can": None,
    },
    "sound": {
        "health": {"board": {"temp_c": 50.1, "under_voltage": False}, "containers": containers("voice-assistant"),
                   "hil_locked": False},
        "supply_v": 4.96, "disk_free_gb": 174.6, "disk_used": 0.246, "clock_synced": True, "wire_mbps": 1000,
        "usb": ["2886:0018"], "pci": ["14e4:2712"], "lamp_line": True, "sensor_hub": False, "hub_words": [],
        "can": None,
    },
}


@pytest.fixture
def robot():
    return copy.deepcopy(ROBOT)


def bad(robot, *sections, hub=False):
    """Что не так на роботе: {что проверяли: как сейчас}."""
    sections = sections or check.SECTIONS
    rows = [pair for role in check.ROLES for pair in check.rows_of(role, robot[role], sections, hub)]
    return {row.what: row.now for _, row in rows if not row.good}


def test_the_robot_as_it_is_passes(robot):
    assert bad(robot) == {}


def test_an_unplugged_lidar_is_named_with_the_cable_to_look_at(robot):
    robot["main"]["usb"].remove("1a86:55d4")
    assert bad(robot) == {"лидар": "нет"}
    rows = check.rows_of("main", robot["main"], ("devices",), False)
    assert "! лидар" in check.table(rows) and "чёрный кабель" in check.table(rows)


def test_a_silent_controller_points_at_the_motor_power(robot):
    del robot["main"]["can"]["controllers"]["81"]
    assert bad(robot) == {"регулятор 81, левое заднее": "молчит"}


@pytest.mark.parametrize("words, now", [
    ({"volts": 31.8, "fet_c": 26.0}, "31,8 В, 26,0 °C"),
    ({"volts": 41.2, "fet_c": 74.5}, "41,2 В, 74,5 °C"),
    ({"fet_c": 26.0}, "26,0 °C"),
])
def test_flat_battery_hot_controller_and_no_voltage_are_not_fine(robot, words, now):
    robot["main"]["can"]["controllers"]["49"] = words
    assert bad(robot, "motors")["регулятор 49, левое переднее"] == now


def test_one_controller_below_the_others_is_a_bad_contact(robot):
    robot["main"]["can"]["controllers"]["94"]["volts"] = 39.9
    assert bad(robot) == {"разница между ними": "1,6 В"}


@pytest.mark.parametrize("bus, what", [
    ({"state": "BUS-OFF", "bitrate": 500000, "controllers": {}}, "шина CAN"),
    ({"state": "ERROR-ACTIVE", "bitrate": 250000, "controllers": {}}, "шина CAN"),
    ({"state": "ERROR-ACTIVE", "bitrate": 500000, "error": "No such device"}, "шина CAN"),
    (None, "шина CAN"),
])
def test_a_broken_bus(robot, bus, what):
    robot["main"]["can"] = bus
    assert what in bad(robot)


def test_a_stranger_on_the_bus(robot):
    robot["main"]["can"]["controllers"]["7"] = {"volts": 41.0}
    assert bad(robot) == {"чужие на шине": "7"}


def test_board_troubles(robot):
    robot["vision"]["health"]["board"].update(temp_c=84.0, fan_rpm=0, under_voltage=True)
    robot["vision"].update(supply_v=4.6, wire_mbps=100, clock_synced=False, disk_used=0.95)
    robot["vision"]["health"]["containers"][0]["health"] = "unhealthy"
    assert bad(robot) == {
        "питание 5 В": "4,60 В", "просадка питания": "есть", "процессор": "84,0 °C", "вентилятор": "0 об/мин",
        "сеть по проводу": "100 Мбит/с", "часы": "сами по себе", "карта памяти": "95 %, свободно 88 ГБ",
        "контейнеры": "не так: oak-d"}


def test_a_board_without_the_health_agent_is_not_fine(robot):
    robot["sound"]["health"] = {"error": "timed out"}
    assert bad(robot) == {"контейнеры": "агент здоровья молчит"}


def test_a_board_that_does_not_answer(robot):
    robot["sound"] = {"silent": "ssh: нет ответа"}
    assert bad(robot) == {"плата": "молчит"}


def test_the_sensor_hub_is_asked_about_only_when_expected(robot):
    assert "плата датчиков" not in bad(robot)
    assert bad(robot, hub=True) == {"плата датчиков": "нет"}


def test_the_hub_speaks_for_its_sensors_and_the_stop_button(robot):
    robot["sound"].update(sensor_hub=True, hub_words=[
        "sensor hub: firmware 3.4.0, protocol 3, board 2, reset reason 1, uid ABC", "sensor hub errors: tof, gas_sensor",
        "emergency stop button is pressed: the motors have no power"])
    assert bad(robot, hub=True) == {"её датчики": "tof, gas_sensor", "грибок": "нажат"}
    robot["sound"]["hub_words"] += ["sensor hub errors cleared", "emergency stop button is released"]
    assert bad(robot, hub=True) == {}


def test_only_motors_asks_only_main(robot, monkeypatch, capsys):
    asked = []
    monkeypatch.setattr(check, "take", lambda role: asked.append(role) or robot[role])
    assert check.main(["--only", "motors"]) == 0
    assert asked == ["main"]
    printed = capsys.readouterr().out
    assert "Всё в норме: 6 из 6" in printed and "лампы" not in printed and "грибок" in printed


def test_a_fault_and_the_bench_lock_reach_the_verdict(robot, monkeypatch, capsys):
    robot["main"]["health"]["hil_locked"] = True
    robot["main"]["can"]["controllers"] = {}
    monkeypatch.setattr(check, "take", lambda role: robot[role])
    assert check.main([]) == 1
    printed = capsys.readouterr().out
    assert "замок стенда HIL" in printed and "Не так 4 из" in printed


def test_a_board_is_asked_with_the_probe_itself(monkeypatch):
    sent = {}

    def ssh(role, command, timeout, stdin_text):
        sent.update(role=role, command=command, text=stdin_text)
        return 0, "приветствие оболочки\n" + json.dumps({"usb": []}) + "\n", ""

    monkeypatch.setattr(check.gate, "ssh", ssh)
    assert check.take("vision") == {"usb": []}
    assert sent["command"] == "python3 -" and "def snapshot()" in sent["text"]
    monkeypatch.setattr(check.gate, "ssh", lambda *_, **__: (255, "", "Connection refused"))
    assert check.take("vision") == {"silent": "Connection refused"}


@pytest.mark.parametrize("kind, data, words", [
    (9, struct.pack(">ihh", -1520, 31, -120), {"erpm": -1520}),
    (16, struct.pack(">hhhh", 263, 250, 3, 0), {"fet_c": 26.3}),
    (27, struct.pack(">ihh", 100500, 415, 0), {"volts": 41.5}),
])
def test_vesc_frames(kind, data, words):
    assert probe.decode(probe.CAN_EFF_FLAG | kind << 8 | 81, data) == (81, words)


@pytest.mark.parametrize("ident, data", [(5 << 8 | 81, b"\0" * 8), (27 << 8 | 81, b"\0\0")])
def test_foreign_and_cut_frames_are_skipped(ident, data):
    assert probe.decode(ident, data) is None


def test_the_probe_lists_what_is_plugged_in(tmp_path):
    for name, vendor, product in (("usb1", "1d6b", "0002"), ("1-1", "1a86", "55d4"), ("1-1.interface", "", "")):
        folder = tmp_path / name
        folder.mkdir()
        if vendor:
            (folder / "idVendor").write_text(vendor + "\n")
            (folder / "idProduct").write_text(product + "\n")
    assert probe.usb_devices(str(tmp_path)) == ["1a86:55d4"]
