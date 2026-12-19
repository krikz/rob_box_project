"""Камера за роботом для съёмки (#5773): имена и счёт кадров. ROS не нужен.

Сама камера - сенсор в сим-URDF (``rob_box_description/urdf/rob_box.xacro``, флаг окружения ``SIM_CHASE_CAMERA``):
звено позади робота и над ним, кадры пишет сам сенсор (``<save>``) в ``<каталог>/<имя сенсора>_<номер>.png``.
Здесь - то, что нужно знать о ней launch-файлу и сборке ролика.

Шаг сенсора в Gazebo Fortress - целые миллисекунды: 10 Гц дают ровно 100 мс, а 15 Гц - 66 мс, а не 66,67 (замер
14.12.2026: 15,19 кадра на секунду sim-времени при заданных 15). Кадры нумеруются с нуля, и кадр ``n`` снят в
sim-время ``n * шаг`` - если подписчик был с первой секунды мира (его держит ``sim.launch.py``): без подписчика
сенсор не рендерит, а после поздней подписки догоняет счёт кадров, и sim-время на это время встаёт.
"""

from __future__ import annotations

import math
from typing import Mapping

#: Тема кадров камеры в ign-transport. В ROS и в сеть робота она не идёт.
CHASE_CAMERA_TOPIC = "/sim/video/chase"
#: Имя файла кадра: Fortress пишет «модель::звено::сенсор_номер.png». Звено камеры и base_link слиты с корневым
#: base_footprint (неподвижные соединения URDF), поэтому в имени он.
FRAME_PREFIX = "rob_box::base_footprint::chase_camera_"


def chase_camera_enabled(environment: Mapping[str, str]) -> bool:
    """Флаг ``SIM_CHASE_CAMERA`` - так же, как его читает xacro (``true`` или ``1``, регистр не важен)."""
    return environment.get("SIM_CHASE_CAMERA", "false").strip().lower() in ("true", "1")


def frame_step_s(rate_hz: float) -> float:
    """Шаг кадров сенсора по sim-времени, с: ``1/частота``, обрезанное до целых миллисекунд."""
    if not rate_hz > 0:
        raise ValueError(f"частота камеры {rate_hz!r}: нужна больше нуля")
    step_ms = math.floor(1000.0 / rate_hz + 1e-9)
    if step_ms < 1:
        raise ValueError(f"частота камеры {rate_hz} Гц: шаг меньше миллисекунды")
    return step_ms / 1000.0


def frame_time_s(index: int, rate_hz: float) -> float:
    """Sim-время кадра с номером ``index`` (с нуля), с."""
    if index < 0:
        raise ValueError(f"номер кадра {index}: нужен не меньше нуля")
    return index * frame_step_s(rate_hz)


def frame_at(sim_time_s: float, rate_hz: float) -> int:
    """Номер последнего кадра, снятого не позже ``sim_time_s``."""
    if sim_time_s < 0:
        raise ValueError(f"sim-время {sim_time_s}: нужно не меньше нуля")
    return int(math.floor(sim_time_s / frame_step_s(rate_hz) + 1e-9))


def frame_name(index: int) -> str:
    return f"{FRAME_PREFIX}{index}.png"
