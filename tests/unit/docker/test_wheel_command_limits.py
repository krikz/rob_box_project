"""Предел команды скорости колёс в URDF не режет то, что разрешил diff_drive_controller (#6302, Lyrical).

В ros2_control 6 (Lyrical) ``ResourceManager`` сам применяет ``JointSaturationLimiter`` к командным интерфейсам по
``<param name="min"/"max">`` из ``<ros2_control>`` — в журнале ``controller_manager``: ``has velocity limits: true``.
На Humble эти числа были справочными. Стояло ±10 рад/с (с подписью «м/с»): 10 × 0,1143 м ≈ 1,14 м/с на колесо, а
``diff_drive_controller`` разрешает 1,5 м/с и 3,0 рад/с. Ограничитель режет каждое колесо отдельно, поэтому при обрезке
внешнего колеса робот поворачивает не так, как просили (джойстик: полный ход с поворотом).

Страж держит одно число ``wheel_cmd_limit`` на все командные интерфейсы колёс (VESC и сим) и проверяет, что оно
не меньше того, что нужно внешнему колесу по пределам ``diff_drive`` (служба робота, bringup и сим — числа читаются
из файлов), и не больше потолка железа
(duty 100 %: ``max_rps / gear_ratio · 2π``).
"""

import math
import re
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
XACRO = ROOT / "src/rob_box_description/urdf/rob_box_ros2_control.xacro"
ROBOT_CONTROLLERS = ROOT / "docker/main/config/controllers/controller_manager.yaml"  # служба ros2-control на роботе
BRINGUP_CONTROLLERS = ROOT / "docker/main/config/vesc_nexus/robot_controller.yaml"  # rob_box_bringup/rob_box_control.launch.py
SIM_DRIVE = ROOT / "src/rob_box_sim/config/sim_drive.yaml"


def _xacro() -> str:
    return XACRO.read_text(encoding="utf-8")


def _limit() -> float:
    match = re.search(r'<xacro:property\s+name="wheel_cmd_limit"\s+value="([0-9.]+)"\s*/>', _xacro())
    assert match, "нет xacro-свойства wheel_cmd_limit — предел колёс должен задаваться одним числом"
    return float(match.group(1))


def _diff_drive(path: Path) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))["diff_drive_controller"]["ros__parameters"]


def _get(params: dict, dotted: str) -> float:
    """Параметр diff_drive: и плоским ключом ``linear.x.max_velocity``, и вложенным ``linear: x: max_velocity``."""
    if dotted in params:
        return float(params[dotted])
    node = params
    for part in dotted.split("."):
        node = node[part]
    return float(node)


def _required_wheel_speed(params: dict) -> float:
    """Скорость внешнего колеса, рад/с, при максимальных линейной и угловой скорости diff_drive разом."""
    linear = _get(params, "linear.x.max_velocity")
    angular = _get(params, "angular.z.max_velocity")
    return (linear + angular * _get(params, "wheel_separation") / 2.0) / _get(params, "wheel_radius")


def test_every_wheel_command_interface_uses_the_one_limit() -> None:
    blocks = re.findall(r'<command_interface name="velocity">(.*?)</command_interface>', _xacro(), flags=re.S)
    assert len(blocks) == 8, "4 колеса VESC + 4 колеса сима"
    for block in blocks:
        params = dict(re.findall(r'<param name="(min|max)">([^<]+)</param>', block))
        assert params == {"min": "${-wheel_cmd_limit}", "max": "${wheel_cmd_limit}"}, params


@pytest.mark.parametrize("controllers", [ROBOT_CONTROLLERS, BRINGUP_CONTROLLERS, SIM_DRIVE], ids=["robot", "bringup", "sim"])
def test_limit_does_not_cut_what_diff_drive_allows(controllers: Path) -> None:
    params = dict(_diff_drive(ROBOT_CONTROLLERS if controllers == SIM_DRIVE else controllers))
    if controllers == SIM_DRIVE:
        params.update(_diff_drive(SIM_DRIVE))  # сим поверх боевых параметров, как второй <parameters> плагина
    required = _required_wheel_speed(params)
    assert _limit() >= required, (
        f"{controllers.name}: внешнему колесу нужно {required:.1f} рад/с, предел {_limit()} — "
        "ограничитель ros2_control обрежет колесо и исказит поворот"
    )


def test_limit_stays_below_the_hardware_ceiling() -> None:
    text = _xacro()
    gear_ratio = float(re.search(r'<param name="gear_ratio">([0-9.]+)</param>', text).group(1))
    max_rps = min(float(value) for value in re.findall(r'<param name="max_rps">([0-9.]+)</param>', text))
    ceiling = max_rps / gear_ratio * 2.0 * math.pi  # duty 100 %
    assert _limit() <= ceiling, f"предел {_limit()} рад/с выше потолка железа {ceiling:.1f} рад/с"
