"""Порядок BT перед FollowPath: нужен ли сначала разворот на месте (#4475).

Дерево NavigateToPose само разворот не вставляет: recovery `Spin` крутит фиксированные
1.57 рад уже после провала FollowPath. Этот модуль — тот шаг, который дерево делает
до FollowPath. Код выбирает угол (`turn_in_place`) и говорит, какой узел дерева идёт
следующим. LLM и текст промпта здесь не участвуют.

На роботе узел дерева зовёт `turn_in_place.turn_before_follow`: разворот лицом к пути,
когда цель позади и смотрит назад. Ветка «нос в стене» (`turn_in_place.free_spin`) узлом
не вызывается (заголовок `turn_in_place`); здесь она включается ключом ``wall_turn`` —
для её тестов и для прогона в HIL перед включением.
"""

from __future__ import annotations

from typing import Optional, Sequence, Tuple

from rob_box_teleop.proximity import Body
from rob_box_teleop.turn_in_place import REAR_AXLE_X_M, free_spin, turn_before_follow

Point = Tuple[float, float]
Pose = Tuple[float, float, float]

#: Имена узлов — те же, что в navigate_to_pose_w_replanning.xml (разворот — штатный Spin с is_recovery="false").
SPIN = "Spin"
FOLLOW = "FollowPath"
#: Робот «стоит»: пороги движения защиты (proximity.Thresholds), не новый допуск.
STILL_V_MPS = 0.03
STILL_W_RAD_S = 0.10


def next_bt_node(
    body: Body,
    pose: Pose,
    points: Sequence[Point],
    path: Sequence[Point],
    clearance_m: float,
    progress_m: float,
    *,
    vx: float = 0.0,
    wz: float = 0.0,
    pivot_x: float = REAR_AXLE_X_M,
    goal_yaw: Optional[float] = None,
    wall_turn: bool = False,
) -> Tuple[str, Optional[float]]:
    """Следующий узел дерева и угол разворота.

    Путь есть, сдвиг с начала цели не больше нуля, корпус стоит. Тогда ``("Spin", угол)``,
    если цель позади и смотрит от текущего курса дальше ±90° (``goal_yaw`` — курс цели в системе
    ``pose``, ``None`` — неизвестен), а дуга разворота свободна. Иначе ``("FollowPath", None)``:
    едем как раньше, фиксированный Spin не вставляется. Отрицательный прогресс (откат) — тот же
    ноль: вперёд не продвинулись.

    ``wall_turn=True`` добавляет ветку «нос в стене» (`free_spin`): на роботе она выключена.
    """
    if not path or progress_m > 0.0 or abs(vx) > STILL_V_MPS or abs(wz) > STILL_W_RAD_S:
        return FOLLOW, None
    spin = turn_before_follow(body, pose, points, path, clearance_m, goal_yaw, pivot_x=pivot_x)
    if spin is None and wall_turn:
        spin = free_spin(body, pose, points, path, clearance_m, pivot_x=pivot_x)
    if spin is None:
        return FOLLOW, None
    return SPIN, spin
