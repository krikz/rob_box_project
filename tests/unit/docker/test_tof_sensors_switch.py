"""Один выключатель дальномеров у пола (#6972): ``TOF_SENSORS`` на двух платах робота, в симе и на стенде HIL.

Датчики подключены к плате Sound Pi, а звенья датчиков, карты Nav2 и сторож корпуса живут на Main Pi. Число датчиков
на платах разошлось - звеньев меньше, чем облаков: Nav2 отбрасывает облако, места которого не знает, и робот едет как
слепой у пола, хотя датчики работают. Поэтому здесь сверяются оба ``.env`` и все, кто число читает.

Проверяется, что запустит docker compose, а не тексты. Docker не нужен.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
MAIN = REPO / "docker" / "main"
SOUND = REPO / "docker" / "sound"
SIM = REPO / "docker" / "sim"

sys.path.insert(0, str(REPO / "src" / "rob_box_nav_common"))

from rob_box_nav_common import tof_zones  # noqa: E402

SWITCH = "TOF_SENSORS"
# Звенья датчиков, карты и сторож корпуса.
MAIN_READERS = {"robot-state-publisher", "nav2", "proximity-guard"}
# Мост платы датчиков.
SOUND_READERS = {"sensor-bridge"}


class _Loader(yaml.SafeLoader):
    """SafeLoader + теги слияния compose (``!override`` / ``!reset``)."""


def _passthrough(loader, node):
    if isinstance(node, yaml.SequenceNode):
        return loader.construct_sequence(node)
    if isinstance(node, yaml.MappingNode):
        return loader.construct_mapping(node)
    return loader.construct_scalar(node)


_Loader.add_constructor("!override", _passthrough)
_Loader.add_constructor("!reset", _passthrough)


def _switch(path: Path) -> dict[str, str]:
    """Сервис → значение ``TOF_SENSORS`` в файле compose; сервисов без неё в ответе нет."""
    services = yaml.load(path.read_text(encoding="utf-8"), Loader=_Loader)["services"]  # noqa: S506 - SafeLoader
    found = {}
    for name, service in services.items():
        environment = service.get("environment") or {}
        if isinstance(environment, list):
            environment = dict(item.partition("=")[::2] for item in environment)
        if SWITCH in environment:
            found[name] = str(environment[SWITCH])
    return found


def _dotenv(path: Path) -> str:
    values = re.findall(rf"^{SWITCH}=(.*)$", path.read_text(encoding="utf-8"), re.MULTILINE)
    assert len(values) == 1, f"{path}: {SWITCH} задан {len(values)} раз"
    return values[0].strip()


@pytest.mark.parametrize(
    ("compose", "readers"),
    [(MAIN / "docker-compose.yaml", MAIN_READERS), (SOUND / "docker-compose.yaml", SOUND_READERS)],
    ids=["main", "sound"],
)
def test_every_reader_takes_the_number_from_dotenv_and_is_off_without_it(compose, readers):
    assert _switch(compose) == {name: "${TOF_SENSORS:-0}" for name in readers}


def test_both_boards_have_the_same_number_of_sensors():
    main, sound = _dotenv(MAIN / ".env"), _dotenv(SOUND / ".env")
    assert main == sound
    tof_zones.sensors_of(main)  # чужое число - ValueError: nav2 с ним не стартует


def test_sim_switches_the_same_readers_with_its_own_flag():
    switched = _switch(SIM / "compose.yaml")
    assert MAIN_READERS <= set(switched)
    assert set(switched.values()) == {"${SIM_TOF:-}"}  # пусто - без датчиков, как на роботе


def test_stand_drives_without_the_sensors_of_the_real_robot():
    """В HIL робот стоит в мастерской, а едет по Gazebo: облака его настоящих датчиков легли бы в карту сима."""
    assert _switch(MAIN / "compose.hil.yaml") == {name: "0" for name in MAIN_READERS}


def test_nav2_overlay_is_laid_by_the_robot_script_only():
    """Второе место, где кладут tof.yaml, разошлось бы с выключателем: карты без датчиков или датчики мимо карт."""
    compose = (SIM / "compose.yaml").read_text(encoding="utf-8")
    assert "tof.yaml" not in compose
    assert (MAIN / "config" / "nav2" / "tof.yaml").is_file()
    assert "/config/nav2/tof.yaml" in (MAIN / "scripts" / "nav2" / "start_nav2_direct.sh").read_text(encoding="utf-8")
