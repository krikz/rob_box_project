"""Параметры battery_state_broadcaster — режим ``batteries`` ros2_controllers 6.11.1 (Lyrical, #6302).

Набор №3 на роботе 21.12: контроллер не поднялся — «parameter 'batteries' is not initialized». В 6.11.1 параметр
``batteries`` объявлен без значения по умолчанию (обязателен), устаревший режим ``sensor_name`` требует его пустым
(иначе «You cannot use both 'sensor_name' and 'batteries'»), а пустой список ``batteries: []`` парсер параметров ROS 2
не принимает («rcl parameter structure contains no value») — режим ``sensor_name`` из файла не настроить вообще.
Режим ``batteries`` читает интерфейс ``<батарея>/battery_voltage``: его отдаёт vesc_nexus (krikz/vesc_nexus#13).

Параметры версии — из сгенерированного battery_state_broadcaster_parameters.hpp пакета
ros-lyrical-battery-state-broadcaster 6.11.1 (образ ros2-control набора №3) и
https://github.com/ros-controls/ros2_controllers/blob/6.11.1/battery_state_broadcaster/src/battery_state_broadcaster.cpp
(``on_configure``, ``state_interface_configuration``).
"""

import re
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
ROBOT = ROOT / "docker/main/config/controllers/controller_manager.yaml"  # служба ros2-control на роботе
VESC_NEXUS = ROOT / "src/vesc_nexus/src/vesc_nexus/src/vesc_system_hardware_interface.cpp"

#: Флаги ``interfaces.<батарея>.*``: true — контроллер читает ещё и интерфейс ``<батарея>/<флаг>``.
INTERFACE_FLAGS = {
    "battery_temperature",
    "battery_current",
    "battery_charge",
    "battery_percentage",
    "battery_power_supply_status",
    "battery_power_supply_health",
    "battery_present",
}
#: Свойства ``<батарея>.*``.
BATTERY_PROPERTIES = {
    "minimum_voltage",
    "maximum_voltage",
    "capacity",
    "design_capacity",
    "power_supply_technology",
    "location",
    "serial_number",
}
#: Верхний уровень 6.11.1: ``sensor_name``, ``design_capacity`` и ``power_supply_technology`` — устаревший режим.
TOP_LEVEL_6_11 = {"batteries", "sensor_name", "design_capacity", "power_supply_technology"}
#: Параметры любого контроллера (controller_interface 6.14).
CONTROLLER_6_14 = {"update_rate", "is_async", "thread_priority", "type"}


def _flat(params: dict, prefix: str = "") -> dict:
    flat = {}
    for key, value in params.items():
        name = f"{prefix}{key}"
        if isinstance(value, dict):
            flat.update(_flat(value, f"{name}."))
        else:
            flat[name] = value
    return flat


def _config() -> dict:
    return yaml.safe_load(ROBOT.read_text(encoding="utf-8"))


def _params() -> dict:
    return _config()["battery_state_broadcaster"]["ros__parameters"]


def _batteries() -> list:
    return list(_params().get("batteries") or [])


def test_controller_manager_loads_the_broadcaster() -> None:
    controllers = _config()["controller_manager"]["ros__parameters"]
    assert controllers["battery_state_broadcaster"]["type"] == "battery_state_broadcaster/BatteryStateBroadcaster"


def test_batteries_mode_and_not_sensor_name() -> None:
    params = _params()
    assert "sensor_name" not in params, (
        "sensor_name в 6.11.1 из файла не настроить: нужен пустой batteries, а «batteries: []» парсер не принимает"
    )
    batteries = _batteries()
    assert batteries, "batteries обязателен: без него контроллер не поднимется («parameter 'batteries' is not initialized»)"
    assert all(isinstance(name, str) and name for name in batteries), batteries
    assert len(set(batteries)) == len(batteries), f"имена батарей должны быть уникальны: {batteries}"


def test_only_parameters_the_lyrical_broadcaster_declares() -> None:
    allowed = set(TOP_LEVEL_6_11) | CONTROLLER_6_14
    for battery in _batteries():
        allowed |= {f"interfaces.{battery}.{flag}" for flag in INTERFACE_FLAGS}
        allowed |= {f"{battery}.{name}" for name in BATTERY_PROPERTIES}
    unknown = sorted(set(_flat(_params())) - allowed)
    assert not unknown, f"battery_state_broadcaster 6.11.1 молча проигнорирует {unknown}"


def test_power_supply_technology_is_a_battery_state_enum() -> None:
    for battery in _batteries():
        technology = (_params().get(battery) or {}).get("power_supply_technology", 0)
        assert isinstance(technology, int) and 0 <= technology <= 8, (battery, technology)


def _exported_by_vesc_nexus() -> set:
    """Интерфейсы, которые vesc_nexus добавляет сам: ``unlisted.emplace_back("<префикс>", doubleInterface("<имя>"))``."""
    source = VESC_NEXUS.read_text(encoding="utf-8")
    found = re.findall(r'emplace_back\(\s*"([^"]+)"\s*,\s*doubleInterface\(\s*"([^"]+)"\s*\)', source)
    return {f"{prefix}/{name}" for prefix, name in found}


def test_vesc_nexus_exports_every_interface_the_broadcaster_reads() -> None:
    if not VESC_NEXUS.exists():
        pytest.skip("подмодуль src/vesc_nexus не выгружен")
    exported = _exported_by_vesc_nexus()
    assert "battery/voltage" in exported, f"разбор исходника vesc_nexus сломался: {sorted(exported)}"
    params = _params()
    wanted = set()
    for battery in _batteries():
        wanted.add(f"{battery}/battery_voltage")
        flags = ((params.get("interfaces") or {}).get(battery)) or {}
        wanted |= {f"{battery}/{flag}" for flag, enabled in flags.items() if enabled}
    missing = sorted(wanted - exported)
    assert not missing, f"контроллер не найдёт интерфейсы {missing}: vesc_nexus отдаёт {sorted(exported)}"
