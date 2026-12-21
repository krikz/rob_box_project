"""SimpleGoalChecker: защёлка xy пускает «цель взята» за пределами 0.25 м; в Nav2 1.5 у неё появился сброс.

Источник правил — nav2_controller/plugins/simple_goal_checker.cpp, тег 1.5.4 (Lyrical, #6302), ``isGoalReached`` и
``isGoalXYReached``. ``check_xy_`` снимается внутри допуска xy, когда ``stateful``; ``reset()`` зовёт только
``controller_server`` на новом пути (``setPlannerPath``).

Nav2 1.1 (Humble) объявлял три ключа: ``xy_goal_tolerance``, ``yaw_goal_tolerance``, ``stateful`` — и выход из xy
защёлку не возвращал: Depot M1 18.11.2026 (depot4694_m1yaw_20261118T0239Z) — заход в 0.25 м на ~0.6 с, уход до
0.486 м, курс в допуске → SUCCEEDED в полуметре от цели. Поэтому в боевом yaml ``stateful: false``
(xy и курс одновременно; цена — качание у цели, Nav2 #5166).

Nav2 1.5 добавил:
- ``xy_goal_tolerance_buffer`` (умолчание 0.0): при ``stateful`` выход дальше допуск + буфер возвращает проверку xy —
  ту самую дыру M1 это закрывает (тест ниже). Переход на ``stateful: true`` с буфером — отдельное решение после
  прогона в симе; сейчас yaml оставлен как был.
- ``path_length_tolerance`` (умолчание 1.0 м): цель не считается взятой, пока отрезок пути до неё длиннее.

Файл не запускает Nav2: он держит yaml и модель этого C++. На стенде 1.5 не проверялось.
"""

from __future__ import annotations

import math
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
PARAMS = REPO / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"

XY_TOL = 0.25
YAW_TOL = 0.22
# depot4694_m1yaw_20261118T0239Z: entered 0.25 m ~0.6 s, then 0.486 m, yaw 10.7°.
M1_OUT_M = 0.486
M1_YAW_RAD = math.radians(10.7)


class SimpleGoalChecker:
    """Модель isGoalReached / isGoalXYReached / reset плагина 1.5.4. Не живой плагин."""

    def __init__(
        self,
        *,
        xy: float = XY_TOL,
        yaw: float = YAW_TOL,
        stateful: bool,
        xy_buffer: float = 0.0,
        path_length_tolerance: float = 1.0,
    ) -> None:
        self._xy_sq = xy * xy
        self._reset_sq = (xy + xy_buffer) ** 2
        self._xy_buffer = xy_buffer
        self._yaw = yaw
        self._stateful = stateful
        self._path_length_tolerance = path_length_tolerance
        self.check_xy = True

    def reset(self) -> None:
        self.check_xy = True

    def is_goal_reached(
        self,
        query_xy: tuple[float, float],
        query_yaw: float,
        goal_xy: tuple[float, float] = (0.0, 0.0),
        goal_yaw: float = 0.0,
        remaining_path_m: float = 0.0,
    ) -> bool:
        if remaining_path_m > self._path_length_tolerance:
            return False
        dx = query_xy[0] - goal_xy[0]
        dy = query_xy[1] - goal_xy[1]
        if self.check_xy:
            if dx * dx + dy * dy > self._xy_sq:
                return False
            if self._stateful:
                self.check_xy = False
        elif self._stateful and self._xy_buffer > 0.0:
            if dx * dx + dy * dy > self._reset_sq:
                self.check_xy = True
                return False
        dyaw = math.atan2(math.sin(query_yaw - goal_yaw), math.cos(query_yaw - goal_yaw))
        return abs(dyaw) <= self._yaw


def _checker() -> dict:
    doc = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))
    return doc["controller_server"]["ros__parameters"]


def _m1_ticks(**settings) -> tuple[bool, bool]:
    """Внутри xy при курсе вне допуска, затем 0.486 м от цели при курсе в допуске."""
    gc = SimpleGoalChecker(**settings)
    inside_bad_yaw = gc.is_goal_reached((0.24, 0.0), 0.50)
    outside_good_yaw = gc.is_goal_reached((M1_OUT_M, 0.0), M1_YAW_RAD)
    return inside_bad_yaw, outside_good_yaw


def test_stateful_without_buffer_succeeds_after_leaving_xy():
    """Дыра M1: защёлка на заходе в 0.25 м, затем успех в 0.486 м по курсу. В 1.5 с буфером 0 — то же."""
    assert M1_YAW_RAD < YAW_TOL
    assert M1_OUT_M > XY_TOL
    inside_bad_yaw, outside_good_yaw = _m1_ticks(stateful=True)
    assert inside_bad_yaw is False
    assert outside_good_yaw is True


def test_stateful_with_buffer_rejects_after_leaving_the_buffer():
    """Nav2 1.5: буфер возвращает проверку xy, когда робот ушёл дальше допуск + буфер."""
    inside_bad_yaw, outside_good_yaw = _m1_ticks(stateful=True, xy_buffer=0.10)
    assert inside_bad_yaw is False
    assert M1_OUT_M > XY_TOL + 0.10
    assert outside_good_yaw is False
    # Внутри буфера защёлка держится: качания на границе допуска нет.
    gc = SimpleGoalChecker(stateful=True, xy_buffer=0.10)
    assert gc.is_goal_reached((0.24, 0.0), 0.50) is False
    assert gc.is_goal_reached((0.30, 0.0), M1_YAW_RAD) is True


def test_stateless_rejects_after_leaving_xy():
    inside_bad_yaw, outside_good_yaw = _m1_ticks(stateful=False)
    assert inside_bad_yaw is False
    assert outside_good_yaw is False


def test_stateless_still_succeeds_when_xy_and_yaw_together():
    gc = SimpleGoalChecker(stateful=False)
    assert gc.is_goal_reached((0.24, 0.0), M1_YAW_RAD) is True
    assert gc.is_goal_reached((0.24, 0.0), 0.50) is False


def test_reset_only_unlatches_xy():
    gc = SimpleGoalChecker(stateful=True)
    assert gc.is_goal_reached((0.24, 0.0), M1_YAW_RAD) is True
    gc.reset()
    assert gc.check_xy is True
    assert gc.is_goal_reached((M1_OUT_M, 0.0), M1_YAW_RAD) is False


def test_long_remaining_path_is_not_a_reached_goal():
    """Nav2 1.5: путь мимо цели (петля) её не «берёт», пока до конца пути дальше path_length_tolerance."""
    gc = SimpleGoalChecker(stateful=False)
    assert gc.is_goal_reached((0.10, 0.0), 0.0, remaining_path_m=1.2) is False
    assert gc.is_goal_reached((0.10, 0.0), 0.0, remaining_path_m=0.2) is True


def test_yaml_general_goal_checker_is_stateless_with_expected_tolerances():
    cs = _checker()
    checker = cs["general_goal_checker"]
    follow = cs["FollowPath"]
    assert checker["plugin"] == "nav2_controller::SimpleGoalChecker"
    assert checker["stateful"] is False
    assert checker["xy_goal_tolerance"] == XY_TOL
    assert checker["yaw_goal_tolerance"] == YAW_TOL
    # Буфер без stateful ничего не делает; включать — вместе с переходом на stateful (решение после сима).
    assert "xy_goal_tolerance_buffer" not in checker
    # Ворота path_length_tolerance действуют, пока они короче отрезка пути от обработчика (PathHandler.prune_distance):
    # отрезок длиннее допуска — цель не взята. Допуск длиннее отрезка выключил бы их молча.
    assert checker.get("path_length_tolerance", 1.0) <= cs["PathHandler"]["prune_distance"]
    assert follow["xy_goal_tolerance"] == XY_TOL
    assert follow["PathAlign.forward_point_distance"] == 0.20
    # Ключ stateful в блоке DWB Nav2 1.5 не читает (защёлка — у чекера цели выше): в блоке его нет.
    assert "stateful" not in follow
