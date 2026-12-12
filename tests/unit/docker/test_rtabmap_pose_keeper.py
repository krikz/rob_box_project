"""Сторож позы rtabmap: поза робота переживает обрыв питания (#5323).

Узел rtabmap пишет последнюю позу в базу только при своём закрытии. После обрыва питания он ставит робота туда,
где его в последний раз остановили штатно, и по одному лидару себя не находит (HIL 09.12.2026: 0 из 3).
``docker/main/scripts/rtabmap/pose_keeper.py`` пишет позу в файл рядом с картой и на старте отдаёт её узлу —
но только когда файл базы с момента записи не менялся: тогда узел при закрытии в неё ничего не дописал.

Здесь без ROS и без робота проверяется:

* решение на старте (:func:`decide`) — таблица случаев, включая границы порогов;
* когда поза пишется (``Recorder``): сдвиг, остановка, дрожание стоящего робота;
* файл сторожа: две ячейки, запись поверх более старой; оборванная запись оставляет прошлую позу;
* сценарии целиком (``Keeper``) на настоящих файлах: обрыв, штатная остановка, двойной обрыв, перезапуск
  самого сторожа, узел не принял позу, робот поехал раньше подтверждения;
* обвязка ``supervise``: перезапуск с растущей паузой, остановка по SIGTERM;
* скачок позы (``JumpGuard``, #5339): когда узел зовёт очистку глобальной карты стоимости Nav2, а когда нет;
* «потерялся» (``LostGuard``, #5379): путь без привязки к карте — когда узел пишет об этом, а когда молчит;
* ``start_rtabmap.sh``: сторож запускается рядом с узлом и не входит в обязательные процессы.

Чего здесь нет: узел ROS (``run``), приём позы самим rtabmap и то, что Nav2 по запросу действительно убирает
препятствия-призраки, — это проверяется на стенде HIL, вывод — в PR.
"""

from __future__ import annotations

import importlib.util
import inspect
import json
import math
import os
import random
import signal
import subprocess
import sys
import time
import zlib
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
KEEPER_PATH = ROOT / "docker" / "main" / "scripts" / "rtabmap" / "pose_keeper.py"
START_SCRIPT = ROOT / "docker" / "main" / "scripts" / "rtabmap" / "start_rtabmap.sh"

_spec = importlib.util.spec_from_file_location("pose_keeper", KEEPER_PATH)
pose_keeper = importlib.util.module_from_spec(_spec)
sys.modules["pose_keeper"] = pose_keeper  # dataclass ищет модуль класса по имени
_spec.loader.exec_module(pose_keeper)

Pose = pose_keeper.Pose
State = pose_keeper.State

linux_only = pytest.mark.skipif(sys.platform != "linux", reason="сигналы POSIX")

#: Дрожание оценки стоящего робота, замер 09.12.2026 (37 обновлений): размах 0.035 м и 1.33°, σ 7 мм и 0.33°.
MEASURED_JITTER_RANGE_M = 0.035
MEASURED_JITTER_RANGE_DEG = 1.33
MEASURED_JITTER_SIGMA_M = 0.007
MEASURED_JITTER_SIGMA_DEG = 0.33


# ── Пороги ───────────────────────────────────────────────────────────────────


def test_thresholds_sit_above_the_measured_jitter_and_in_order() -> None:
    # Порог записи выше размаха дрожания: стоящий робот на диск не пишет.
    assert pose_keeper.RECORD_MOVE_M > MEASURED_JITTER_RANGE_M
    assert pose_keeper.RECORD_TURN_DEG > MEASURED_JITTER_RANGE_DEG
    # Полоса «встал» шире дрожания, но уже порога записи.
    assert MEASURED_JITTER_RANGE_M < pose_keeper.STILL_MOVE_M < pose_keeper.RECORD_MOVE_M
    assert MEASURED_JITTER_RANGE_DEG < pose_keeper.STILL_TURN_DEG < pose_keeper.RECORD_TURN_DEG
    # Вмешательство — только при расхождении заметнее порога записи с дрожанием: иначе сторож «возвращал» бы
    # позу, которая отличается от записанной лишь тем, что запись делается не на каждое обновление.
    assert pose_keeper.RESTORE_MOVE_M >= pose_keeper.RECORD_MOVE_M + MEASURED_JITTER_RANGE_M
    assert pose_keeper.RESTORE_TURN_DEG >= pose_keeper.RECORD_TURN_DEG + MEASURED_JITTER_RANGE_DEG
    assert pose_keeper.RESTORE_REPEAT_UPDATES < pose_keeper.RESTORE_CONFIRM_UPDATES


def test_heading_difference_wraps_around_180_degrees() -> None:
    moved, turned = Pose(1.0, 2.0, 179.0).distance_to(Pose(4.0, 6.0, -179.0))
    assert moved == pytest.approx(5.0)
    assert turned == pytest.approx(2.0)


# ── Поза из статистики узла ──────────────────────────────────────────────────


def test_pose_is_read_from_the_three_statistics_keys() -> None:
    keys = ["Loop/Id", pose_keeper.STAT_YAW, pose_keeper.STAT_X, "Memory/Working_memory_size", pose_keeper.STAT_Y]
    values = [0.0, -12.5, 1.857, 412.0, 0.323]
    assert pose_keeper.pose_from_stats(keys, values) == Pose(1.857, 0.323, -12.5)


@pytest.mark.parametrize(
    "keys,values",
    [
        ([], []),
        ([pose_keeper.STAT_X, pose_keeper.STAT_Y], [1.0, 2.0]),  # курса нет
        ([pose_keeper.STAT_X, pose_keeper.STAT_Y, pose_keeper.STAT_YAW], [1.0, float("nan"), 3.0]),
        ([pose_keeper.STAT_X, pose_keeper.STAT_Y, pose_keeper.STAT_YAW], [1.0, 2.0, float("inf")]),
    ],
)
def test_update_without_a_complete_finite_pose_is_skipped(keys, values) -> None:
    assert pose_keeper.pose_from_stats(keys, values) is None


# ── Скачок позы: очистка глобальной карты стоимости Nav2 (#5339) ──────────────
#
# Числа — со стенда HIL 10.12.2026 (Depot, настоящий узел rtabmap на Main Pi), сырьё — в PR.

#: Робот стоит в R3; через тему начальной позы узлу на 3 с задали позу R2 и вернули прежнюю. Без очистки в
#: глобальной карте стоимости осталось 115 новых смертельных клеток, 96 из них дальше трёх метров от робота.
STAND_HERE = Pose(-3.535, 2.354, 99.81)
STAND_THERE = Pose(-2.0, 0.0, 180.0)
#: Поворот на месте на 60° и обратно, тоже через тему: поза сдвинулась на 2 мм.
STAND_TURNED = Pose(-3.535, 2.354, 39.81)
#: Стоящему роботу одометрия за обновление насчитывает 0.011–0.023 м пути: дрожание оценки.
STANDING_PATH_STEP_M = 0.017
#: Обычная езда (цель R7 и разворот к R2), подряд по обновлениям: поза узла и путь одометрии за обновление.
#: В обновлениях без привязки узел поправку map → odom не отдаёт (в этой записи — в 27 из 46).
STAND_DRIVE = [
    (-1.923, -0.028, 170.8, 0.005),
    (-2.009, -0.022, 172.8, 0.093),
    (-2.157, -0.019, 176.7, 0.148),
    (-2.301, -0.024, 179.5, 0.147),
    (-2.447, -0.023, 179.7, 0.147),
    (-2.594, -0.020, 179.0, 0.149),
    (-2.738, -0.025, -179.5, 0.148),
    (-2.886, -0.027, -179.6, 0.151),
    (-3.030, -0.031, -178.8, 0.144),
    (-3.179, -0.034, -177.9, 0.151),
    (-3.326, -0.025, 178.7, 0.150),
    (-3.421, -0.019, 176.8, 0.100),
    (-3.466, -0.008, 175.2, 0.051),
    (-3.466, -0.010, 175.2, 0.019),
    (-3.415, -0.012, 175.4, 0.067),
    (-3.314, -0.018, 172.5, 0.104),
    (-3.215, -0.026, 169.8, 0.103),
    (-3.124, -0.047, 171.0, 0.098),
    (-3.042, -0.048, 166.1, 0.088),
    (-2.946, -0.065, 162.4, 0.100),
    (-2.949, -0.059, 160.2, 0.051),
    (-2.965, -0.060, 162.6, 0.031),
    (-2.983, -0.053, 162.8, 0.033),
    (-2.935, -0.067, 161.8, 0.054),
    (-2.868, -0.079, 157.3, 0.071),
    (-2.880, -0.073, 157.9, 0.045),
    (-2.901, -0.071, 158.9, 0.029),
    (-2.862, -0.075, 154.3, 0.067),
    (-2.863, -0.083, 156.6, 0.037),
    (-2.890, -0.075, 157.7, 0.041),
    (-2.854, -0.082, 154.1, 0.066),
    (-2.822, -0.100, 154.3, 0.061),
    (-2.858, -0.088, 156.5, 0.051),
    (-2.881, -0.080, 157.1, 0.050),
    (-2.905, -0.068, 157.8, 0.042),
    (-2.839, -0.085, 153.1, 0.072),
    (-2.863, -0.086, 156.5, 0.055),
    (-2.854, -0.082, 153.4, 0.055),
    (-2.790, -0.106, 149.8, 0.075),
    (-2.772, -0.104, 146.2, 0.039),
    (-2.774, -0.095, 142.9, 0.027),
    (-2.785, -0.075, 139.1, 0.028),
    (-2.778, -0.086, 140.1, 0.042),
    (-2.750, -0.084, 131.4, 0.057),  # разворот на месте: 8.8° за обновление
    (-2.784, -0.084, 139.4, 0.049),
    (-2.779, -0.062, 133.0, 0.043),
]
#: Проход localization R3 → M3 → M5 → M3 → R2 с этим кодом, 215 обновлений, 16.2 м пути: поза сдвинулась
#: дальше насчитанного одометрией пути самое большее на столько (медиана −0.008 м: путь длиннее хорды).
MEASURED_SHIFT_OVER_PATH_M = 0.0006
#: Тот же проход, 106 пар обновлений с привязкой: смена поправки map → odom сдвигает и поворачивает робота
#: на карте самое большее на столько. Сама езда поворачивает позу до 34.7° за обновление.
MEASURED_CORRECTION_SHIFT_M = 0.0019
MEASURED_CORRECTION_TURN_DEG = 0.104
MEASURED_DRIVE_TURN_DEG = 34.7
CORRECTION_NAMES = (pose_keeper.STAT_ODOM_X, pose_keeper.STAT_ODOM_Y, pose_keeper.STAT_ODOM_YAW)
JUMP_LINE = "[pose_keeper] скачок позы на {} ({}): очищаю глобальную карту стоимости Nav2"
DEAF_LINE = (
    "[pose_keeper] Nav2 очистку карты стоимости не слушает — после скачка в ней могут остаться препятствия не там"
)
HEARD_LINE = "[pose_keeper] Nav2 принял очистку карты стоимости"


def same_pose(pose: Pose, other: Pose) -> bool:
    moved, turned = pose.distance_to(other)
    return moved < 1e-9 and turned < 1e-9


def correction_for(base: Pose, base_in_odometry: Pose) -> Pose:
    """Поправка ``map → odom``, при которой робот с такой одометрией стоит в ``base``."""
    return pose_keeper.compose(base, pose_keeper.inverse(base_in_odometry))


class Costmap:
    """Сервис очистки Nav2: считает запросы. ``listening = False`` — сервис не найден."""

    def __init__(self) -> None:
        self.listening = True
        self.asked = 0
        self.cleared = 0

    def clear(self) -> bool:
        self.asked += 1
        if self.listening:
            self.cleared += 1
        return self.listening


class Standing:
    """Стоящий робот: поза та же, одометрия на каждом обновлении насчитывает дрожание."""

    def __init__(self, guard, pose: Pose = STAND_HERE) -> None:
        self.guard = guard
        self.pose = pose
        self.path = 32.6

    def update(self, pose: Pose = None, updates: int = 1) -> None:
        self.pose = self.pose if pose is None else pose
        for _ in range(updates):
            self.path += STANDING_PATH_STEP_M
            self.guard.on_update(self.pose, None, self.path)


def guard_log(capsys: pytest.CaptureFixture) -> list:
    return [line for line in capsys.readouterr().err.splitlines() if line.startswith("[pose_keeper]")]


def test_correction_and_odometry_path_are_read_from_their_own_statistics_keys() -> None:
    keys = [pose_keeper.STAT_X, pose_keeper.STAT_ODOM_YAW, pose_keeper.STAT_Y, pose_keeper.STAT_ODOM_X]
    keys += [pose_keeper.STAT_YAW, pose_keeper.STAT_ODOM_Y, pose_keeper.STAT_ODOMETRY_PATH]
    values = [1.0, 30.0, 2.0, -0.4, 3.0, 0.7, 32.67]
    assert pose_keeper.pose_from_stats(keys, values, CORRECTION_NAMES) == Pose(-0.4, 0.7, 30.0)
    assert pose_keeper.pose_from_stats(keys, values) == Pose(1.0, 2.0, 3.0)
    assert pose_keeper.stat_from_stats(keys, values, pose_keeper.STAT_ODOMETRY_PATH) == 32.67
    # Обновление без поправки или без пути — не ноль, а «нет данных».
    assert pose_keeper.pose_from_stats(keys[:1], values[:1], CORRECTION_NAMES) is None
    assert pose_keeper.stat_from_stats(keys[:1], values[:1], pose_keeper.STAT_ODOMETRY_PATH) is None
    assert pose_keeper.stat_from_stats([pose_keeper.STAT_ODOMETRY_PATH], [float("nan")], keys[-1]) is None


def test_transforms_compose_and_invert_on_the_plane() -> None:
    # Одометрия «метр вперёд» при поправке «повёрнут на 90° в точке (1, 2)» — робот в (1, 3), смотрит на 90°.
    assert same_pose(pose_keeper.compose(Pose(1.0, 2.0, 90.0), Pose(1.0, 0.0, 0.0)), Pose(1.0, 3.0, 90.0))
    correction = Pose(1.5, -0.7, 40.0)
    in_odometry = Pose(3.0, 2.0, -110.0)
    base = pose_keeper.compose(correction, in_odometry)
    assert same_pose(pose_keeper.compose(pose_keeper.inverse(correction), base), in_odometry)
    assert same_pose(correction_for(base, in_odometry), correction)


def test_unchanged_correction_is_no_jump_wherever_the_robot_drives() -> None:
    correction = Pose(0.4, -0.3, 12.0)
    for in_odometry in (Pose(0.0, 0.0, 0.0), Pose(9.0, -4.0, 170.0), Pose(-30.0, 55.0, -91.0)):
        base = pose_keeper.compose(correction, in_odometry)
        assert pose_keeper.jump_of(correction, correction, base) == pytest.approx((0.0, 0.0), abs=1e-9)


def test_correction_jump_is_how_far_the_robot_moved_on_the_map_not_how_far_the_correction_did() -> None:
    # Поправка сдвинулась на метр без поворота — робот на карте сдвинулся на тот же метр.
    in_odometry = Pose(6.0, 1.0, 20.0)
    before = Pose(0.2, 0.1, 3.0)
    after = Pose(1.2, 0.1, 3.0)
    assert pose_keeper.jump_of(before, after, pose_keeper.compose(after, in_odometry)) == pytest.approx((1.0, 0.0))

    # Поправка только повернулась на 2° — её сдвиг нулевой, поворот ниже порога. Но робот в 10 м от начала
    # одометрии уехал на карте на длину дуги, 0.35 м: сканы до и после лягут в разные клетки.
    far = Pose(10.0, 0.0, 0.0)
    before = Pose(0.0, 0.0, 0.0)
    after = Pose(0.0, 0.0, 2.0)
    moved, turned = pose_keeper.jump_of(before, after, pose_keeper.compose(after, far))
    assert moved == pytest.approx(2.0 * 10.0 * math.sin(math.radians(1.0)))
    assert turned == pytest.approx(2.0)
    assert moved > pose_keeper.JUMP_MOVE_M and turned < pose_keeper.JUMP_TURN_DEG

    # И наоборот: привязка повернула робота на месте на 3° вдали от начала одометрии. Поправка сдвинулась на
    # полметра, а отметки сканов вокруг робота — на сантиметры: это не скачок.
    base_before = Pose(8.0, 6.0, 45.0)
    base_after = Pose(8.0, 6.0, 48.0)
    in_odometry = Pose(10.0, 0.0, 0.0)
    before = correction_for(base_before, in_odometry)
    after = correction_for(base_after, in_odometry)
    assert before.distance_to(after)[0] > 0.5
    moved, turned = pose_keeper.jump_of(before, after, base_after)
    assert moved == pytest.approx(0.0, abs=1e-9) and turned == pytest.approx(3.0)
    assert moved < pose_keeper.JUMP_MOVE_M and turned < pose_keeper.JUMP_TURN_DEG


def test_jump_thresholds_sit_far_above_ordinary_driving_and_below_what_blocks_a_goal() -> None:
    # Обычная езда — на два порядка ниже порога, по обоим признакам.
    assert pose_keeper.JUMP_MOVE_M >= 100 * MEASURED_SHIFT_OVER_PATH_M
    assert pose_keeper.JUMP_MOVE_M >= 100 * MEASURED_CORRECTION_SHIFT_M
    assert pose_keeper.JUMP_TURN_DEG >= 40 * MEASURED_CORRECTION_TURN_DEG
    # А поворот самой позы порогом мерить нельзя: езда поворачивает робота всемеро быстрее порога.
    assert MEASURED_DRIVE_TURN_DEG > 5 * pose_keeper.JUMP_TURN_DEG
    # Не выше допуска доезда до цели (general_goal_checker.xy_goal_tolerance): призрак, сдвинутый меньше,
    # цель не перекроет. Поворот на пороге сдвигает отметку на дальности слоя препятствий не больше.
    assert pose_keeper.JUMP_MOVE_M <= 0.25
    assert 2.5 * math.radians(pose_keeper.JUMP_TURN_DEG) <= 0.25
    # Стендовый скачок — далеко за порогом.
    assert STAND_HERE.distance_to(STAND_THERE)[0] > 10 * pose_keeper.JUMP_MOVE_M
    assert pose_keeper.JUMP_SECOND_CLEAR_UPDATES >= 1 and pose_keeper.JUMP_CLEAR_RETRIES >= 1
    # Узел применяет заданную позу на ближайшем обновлении; окно — с запасом на одно-два.
    assert 2 <= pose_keeper.POSE_SET_UPDATES <= 5


def test_guard_clears_the_costmap_of_the_configured_global_costmap() -> None:
    yaml = pytest.importorskip("yaml")
    params = yaml.safe_load((ROOT / "docker/main/config/nav2/nav2_params.yaml").read_text(encoding="utf-8"))
    # Имя сервиса — «/<пространство узла>/clear_entirely_<имя узла>» (nav2_costmap_2d, ClearCostmapService).
    assert pose_keeper.DEFAULT_CLEAR_COSTMAP_SERVICE == "/global_costmap/clear_entirely_global_costmap"
    costmap = params["global_costmap"]["global_costmap"]["ros__parameters"]
    # Чистим ту карту, что живёт в кадре карты и копит сканы; после очистки слой карты помещения её вернёт.
    assert costmap["global_frame"] == "map"
    assert costmap["plugins"][:2] == ["static_layer", "obstacle_layer"]
    # Локальная карта стоимости — в кадре одометрии: скачок позы на карте её не двигает, чистить нечего.
    assert params["local_costmap"]["local_costmap"]["ros__parameters"]["global_frame"] == "odom"


def test_first_update_has_nothing_to_compare_with(capsys: pytest.CaptureFixture) -> None:
    costmap = Costmap()
    guard = pose_keeper.JumpGuard(costmap.clear)
    # Узел сторожа запущен, когда робот давно не в начале карты: первая поза — не скачок.
    guard.on_update(STAND_HERE, STAND_HERE, 32.6)
    assert costmap.asked == 0
    assert guard_log(capsys) == []


def test_stand_drive_never_clears_the_costmap(capsys: pytest.CaptureFixture) -> None:
    costmap = Costmap()
    guard = pose_keeper.JumpGuard(costmap.clear)
    path = 10.0
    worst = 0.0
    previous = None
    for x, y, yaw_deg, step in STAND_DRIVE:
        path += step
        pose = Pose(x, y, yaw_deg)
        if previous is not None:
            worst = max(worst, pose.distance_to(previous)[0] - step)
        previous = pose
        guard.on_update(pose, None, path)
    assert costmap.asked == 0
    assert guard_log(capsys) == []
    # Поза и путь в записи округлены до миллиметра: сдвиг сверх пути — в пределах округления.
    assert worst < 0.002


def test_synthetic_drive_with_a_trembling_correction_never_clears_the_costmap(capsys: pytest.CaptureFixture) -> None:
    costmap = Costmap()
    guard = pose_keeper.JumpGuard(costmap.clear)
    randomness = random.Random(5339)
    correction = Pose(0.3, -0.2, 4.0)
    in_odometry = Pose(0.0, 0.0, 0.0)
    path = 0.0
    for update in range(600):
        # Робот едет от начала одометрии на 13 м и обратно; поправка дрожит вдесятеро сильнее замера,
        # одометрия считает путь честно, привязка есть в каждом втором обновлении.
        reach = 13.5 * abs(math.sin(update / 60.0))
        moved_to = Pose(reach, 0.5 * math.sin(update / 7.0), 90.0 * math.sin(update / 25.0))
        path += moved_to.distance_to(in_odometry)[0]
        in_odometry = moved_to
        correction = Pose(
            correction.x + randomness.uniform(-10, 10) * MEASURED_CORRECTION_SHIFT_M / math.sqrt(2.0),
            correction.y + randomness.uniform(-10, 10) * MEASURED_CORRECTION_SHIFT_M / math.sqrt(2.0),
            correction.yaw_deg + randomness.uniform(-10, 10) * MEASURED_CORRECTION_TURN_DEG / 13.5,
        )
        base = pose_keeper.compose(correction, in_odometry)
        guard.on_update(base, correction if update % 2 else None, path)
    assert costmap.asked == 0
    assert guard_log(capsys) == []


def test_pose_set_through_the_topic_clears_at_once_and_once_more_two_updates_later(
    capsys: pytest.CaptureFixture,
) -> None:
    costmap = Costmap()
    guard = pose_keeper.JumpGuard(costmap.clear)
    robot = Standing(guard)
    robot.update(updates=5)
    assert costmap.asked == 0

    guard.pose_was_set()
    robot.update(STAND_THERE)
    assert costmap.cleared == 1  # сразу: планировщик не должен считать путь по призракам
    robot.update(updates=2)
    assert costmap.cleared == 2  # и ещё раз: скан «до скачка» карта могла нанести после первой очистки
    guard.pose_was_set()
    robot.update(STAND_HERE)
    assert costmap.cleared == 3
    robot.update(updates=50)
    assert (costmap.asked, costmap.cleared) == (4, 4)
    assert guard_log(capsys) == [JUMP_LINE.format("2.81 м и 80.2°", "узлу задали позу")] * 2


def test_shift_beyond_the_odometry_path_is_a_jump_whoever_caused_it(capsys: pytest.CaptureFixture) -> None:
    costmap = Costmap()
    guard = pose_keeper.JumpGuard(costmap.clear)
    robot = Standing(guard)
    robot.update(updates=5)
    # Сторожу никто не сказал, что позу задали (сменили базу, сбросили узел, сообщение потерялось), и привязки
    # в этом обновлении нет: поза просто оказалась в трёх метрах, а одометрия насчитала два сантиметра.
    robot.update(STAND_THERE)
    assert costmap.cleared == 1
    assert guard_log(capsys) == [JUMP_LINE.format("2.81 м и 80.2°", "по одометрии робот проехал 0.02 м")]


@pytest.mark.parametrize("told", [True, False])
def test_turn_in_place_is_a_jump_only_when_the_guard_knows_a_pose_was_set(told: bool) -> None:
    costmap = Costmap()
    guard = pose_keeper.JumpGuard(costmap.clear)
    robot = Standing(guard)
    robot.update(updates=5)
    if told:
        guard.pose_was_set()
    robot.update(STAND_TURNED)
    # Поворот на месте по пути одометрии не отличить от езды. Без привязки и без заданной позы rtabmap курс
    # не меняет, поэтому хватает темы начальной позы; чего сторож скачка так не увидит — см. PR.
    assert costmap.cleared == (1 if told else 0)


def test_pose_set_is_awaited_for_a_few_updates_and_then_driving_counts_as_driving() -> None:
    costmap = Costmap()
    guard = pose_keeper.JumpGuard(costmap.clear)
    robot = Standing(guard)
    robot.update(updates=3)
    guard.pose_was_set()
    # Узел применил позу не на первом обновлении после сообщения, а на последнем в окне.
    robot.update(updates=pose_keeper.POSE_SET_UPDATES - 1)
    assert costmap.asked == 0
    robot.update(STAND_TURNED)
    assert costmap.cleared == 1

    # Окно закрылось: разворот на месте на 8.8° за обновление (стенд) — езда, а не скачок.
    robot.update(updates=10)
    cleared = costmap.cleared
    robot.update(Pose(STAND_TURNED.x, STAND_TURNED.y, STAND_TURNED.yaw_deg + 8.8))
    assert costmap.cleared == cleared
    # В окне тот же разворот очистит карту лишний раз — цена того, что поворот на месте иначе не увидеть.
    guard.pose_was_set()
    robot.update(Pose(STAND_TURNED.x, STAND_TURNED.y, STAND_TURNED.yaw_deg + 17.6))
    assert costmap.cleared == cleared + 1


def test_fast_drive_is_not_a_jump_while_the_odometry_counts_the_path() -> None:
    costmap = Costmap()
    guard = pose_keeper.JumpGuard(costmap.clear)
    path = 5.0
    guard.on_update(Pose(0.0, 0.0, 0.0), None, path)
    # 0.6 м за обновление — вдвое быстрее, чем робот ездит, но одометрия насчитала столько же.
    for step in range(1, 6):
        path += 0.62
        guard.on_update(Pose(0.6 * step, 0.0, 0.0), None, path)
    assert costmap.asked == 0
    # Тот же сдвиг при пути 0.1 м — скачок.
    guard.on_update(Pose(3.6, 0.0, 0.0), None, path + 0.1)
    assert costmap.cleared == 1


@pytest.mark.parametrize(
    "shift_m,expected",
    [
        (pose_keeper.JUMP_MOVE_M + STANDING_PATH_STEP_M + 0.001, 1),
        (pose_keeper.JUMP_MOVE_M + STANDING_PATH_STEP_M - 0.001, 0),
    ],
)
def test_shift_over_the_path_threshold_edge(shift_m: float, expected: int) -> None:
    costmap = Costmap()
    guard = pose_keeper.JumpGuard(costmap.clear)
    robot = Standing(guard)
    robot.update(updates=2)
    robot.update(Pose(STAND_HERE.x + shift_m, STAND_HERE.y, STAND_HERE.yaw_deg))
    assert costmap.cleared == expected


def test_restarted_odometry_neither_hides_nor_invents_a_jump() -> None:
    costmap = Costmap()
    guard = pose_keeper.JumpGuard(costmap.clear)
    guard.on_update(STAND_HERE, None, 32.6)
    # Одометрию перезапустили: её путь начался с нуля. Робот стоит — скачка нет.
    guard.on_update(STAND_HERE, None, 0.01)
    assert costmap.asked == 0
    guard.on_update(STAND_HERE, None, 0.03)
    assert costmap.asked == 0
    # Путь убыл, а поза уехала на три метра — скачок: убывший путь разрешения на сдвиг не даёт.
    guard.on_update(STAND_THERE, None, 0.0)
    assert costmap.cleared == 1


def test_without_the_odometry_path_the_guard_says_so_once_and_keeps_its_other_two_signs(
    capsys: pytest.CaptureFixture,
) -> None:
    costmap = Costmap()
    guard = pose_keeper.JumpGuard(costmap.clear)
    for _ in range(4):
        guard.on_update(STAND_HERE, None, None)
    guard.on_update(STAND_THERE, None, None)  # без пути и без слова о заданной позе скачок не виден
    assert costmap.asked == 0
    guard.pose_was_set()
    guard.on_update(STAND_HERE, None, None)
    assert costmap.cleared == 1
    lines = guard_log(capsys)
    assert len(lines) == 2
    assert pose_keeper.STAT_ODOMETRY_PATH in lines[0] and "скачок позы увижу только" in lines[0]
    assert lines[1] == JUMP_LINE.format("2.81 м и 80.2°", "узлу задали позу")


def test_binding_that_moves_the_correction_is_a_jump(capsys: pytest.CaptureFixture) -> None:
    costmap = Costmap()
    guard = pose_keeper.JumpGuard(costmap.clear)
    # Робот в 10 м от начала одометрии; привязка повернула поправку на 12°: робот на карте повернулся на
    # месте — по пути одометрии этого не увидеть, по поправке видно.
    in_odometry = Pose(10.0, 0.0, 0.0)
    path = 10.0
    before = correction_for(Pose(8.0, 6.0, 45.0), in_odometry)
    after = correction_for(Pose(8.0, 6.0, 57.0), in_odometry)
    guard.on_update(Pose(8.0, 6.0, 45.0), before, path)
    guard.on_update(Pose(8.0, 6.0, 45.0), None, path + 0.02)
    guard.on_update(Pose(8.0, 6.0, 57.0), after, path + 0.04)
    assert costmap.cleared == 1
    assert guard_log(capsys) == [JUMP_LINE.format("0.00 м и 12.0°", "привязка сдвинула поправку map → odom")]


@pytest.mark.parametrize(
    "turn_deg,expected", [(pose_keeper.JUMP_TURN_DEG, 1), (pose_keeper.JUMP_TURN_DEG - 0.1, 0), (-150.0, 1)]
)
def test_correction_turn_threshold_edge(turn_deg: float, expected: int) -> None:
    costmap = Costmap()
    guard = pose_keeper.JumpGuard(costmap.clear)
    in_odometry = Pose(4.0, -1.0, 30.0)
    base = Pose(-2.0, 0.0, 180.0)
    turned = Pose(-2.0, 0.0, 180.0 + turn_deg)
    guard.on_update(base, correction_for(base, in_odometry), 7.0)
    guard.on_update(turned, correction_for(turned, in_odometry), 7.02)
    assert costmap.cleared == expected


def test_jump_seen_without_a_correction_is_not_reported_again_at_the_next_binding() -> None:
    costmap = Costmap()
    guard = pose_keeper.JumpGuard(costmap.clear)
    path = 32.6
    guard.on_update(STAND_HERE, STAND_HERE, path)  # одометрия с нуля: поправка равна позе
    guard.pose_was_set()
    guard.on_update(STAND_THERE, None, path + 0.02)  # скачок; поправку узел в этом обновлении не отдал
    assert costmap.cleared == 1
    guard.on_update(STAND_THERE, None, path + 0.04)
    guard.on_update(STAND_THERE, None, path + 0.06)
    assert costmap.cleared == 2  # плановая вторая очистка
    # Первая привязка после скачка приносит новую поправку. Она далеко от прежней, но этот скачок уже учтён.
    guard.on_update(STAND_THERE, STAND_THERE, path + 0.08)
    for step in range(10):
        guard.on_update(STAND_THERE, STAND_THERE, path + 0.1 + 0.02 * step)
    assert (costmap.asked, costmap.cleared) == (2, 2)


def test_jump_nobody_saw_is_caught_late_by_the_first_binding() -> None:
    costmap = Costmap()
    guard = pose_keeper.JumpGuard(costmap.clear)
    # Пути одометрии в статистике нет, о заданной позе сторож не знает: скачок в момент скачка не виден.
    guard.on_update(STAND_HERE, STAND_HERE, None)
    guard.on_update(STAND_THERE, None, None)
    guard.on_update(STAND_THERE, None, None)
    assert costmap.asked == 0
    # Первая же привязка приносит поправку — и по ней видно, что робот на карте не там, где был.
    guard.on_update(STAND_THERE, STAND_THERE, None)
    assert costmap.cleared == 1


def test_jump_right_after_a_jump_starts_the_count_again() -> None:
    costmap = Costmap()
    guard = pose_keeper.JumpGuard(costmap.clear)
    robot = Standing(guard)
    robot.update(updates=2)
    robot.update(STAND_THERE)
    assert costmap.cleared == 1
    robot.update(STAND_HERE)  # узел позу не удержал и прыгнул обратно
    assert costmap.cleared == 2
    robot.update()
    assert costmap.cleared == 2
    robot.update()
    assert costmap.cleared == 3
    robot.update(updates=10)
    assert costmap.cleared == 3


def test_nav2_that_does_not_listen_yet_is_asked_until_it_takes_the_second_clearing(
    capsys: pytest.CaptureFixture,
) -> None:
    costmap = Costmap()
    costmap.listening = False  # узел сторожа только что запущен и сервис Nav2 ещё не нашёл
    guard = pose_keeper.JumpGuard(costmap.clear)
    robot = Standing(guard)
    robot.update()
    robot.update(STAND_THERE)
    assert (costmap.asked, costmap.cleared) == (1, 0)
    robot.update(updates=6)
    # Первая очистка пропала, вторую узел повторяет на каждом обновлении.
    assert (costmap.asked, costmap.cleared) == (6, 0)
    costmap.listening = True
    robot.update()
    assert (costmap.asked, costmap.cleared) == (7, 1)
    robot.update(updates=20)
    assert (costmap.asked, costmap.cleared) == (7, 1)
    lines = guard_log(capsys)
    assert len(lines) == 3 and lines[0].startswith("[pose_keeper] скачок позы на 2.81 м")
    assert lines[1:] == [DEAF_LINE, HEARD_LINE]


def test_nav2_that_never_listens_is_asked_a_bounded_number_of_times_and_reported_once(
    capsys: pytest.CaptureFixture,
) -> None:
    costmap = Costmap()
    costmap.listening = False
    guard = pose_keeper.JumpGuard(costmap.clear)
    robot = Standing(guard)
    robot.update()
    robot.update(STAND_THERE)
    robot.update(updates=10 * pose_keeper.JUMP_CLEAR_RETRIES)
    # Запрос на скачке, вторая очистка и её повторы — и всё: узел не стучится в Nav2 вечно.
    assert costmap.asked == 2 + pose_keeper.JUMP_CLEAR_RETRIES
    lines = guard_log(capsys)
    assert len(lines) == 2 and lines[1] == DEAF_LINE

    # Следующий скачок — новая попытка, и строка о глухом Nav2 не повторяется, пока он не ответил.
    robot.update(STAND_HERE)
    assert costmap.asked == 3 + pose_keeper.JUMP_CLEAR_RETRIES
    assert [line for line in guard_log(capsys) if "не слушает" in line] == []


def test_first_clearing_refused_and_second_taken_is_enough(capsys: pytest.CaptureFixture) -> None:
    costmap = Costmap()
    costmap.listening = False
    guard = pose_keeper.JumpGuard(costmap.clear)
    robot = Standing(guard)
    robot.update()
    robot.update(STAND_THERE)
    costmap.listening = True
    robot.update(updates=12)
    assert (costmap.asked, costmap.cleared) == (2, 1)
    assert guard_log(capsys)[1:] == [DEAF_LINE, HEARD_LINE]


def test_keeper_own_subscription_to_the_pose_topic_does_not_count_as_the_node_listening() -> None:
    own = ("/", "pose_keeper")
    assert pose_keeper.node_listens([], own) is False
    # Сторож подписан на тему сам (ради чужих сообщений), а узел rtabmap ещё не поднялся.
    assert pose_keeper.node_listens([own], own) is False
    assert pose_keeper.node_listens([own, ("/rtabmap", "rtabmap")], own) is True
    assert pose_keeper.node_listens([("/rtabmap", "rtabmap")], own) is True


def test_node_tells_the_guards_about_every_pose_given_to_rtabmap() -> None:
    code = inspect.getsource(pose_keeper.run_node)
    # Чужие сообщения — подпиской на тему, своё — прямо при отправке: оно может и не вернуться.
    assert "arguments.initialpose_topic, lambda _message: pose_was_set()" in code
    assert "publisher.publish(message)\n        pose_was_set()" in code
    # Обе дороги ведут в одну функцию, а она говорит обоим сторожам: скачка и «потерялся».
    told = code[
        code.index("def pose_was_set() -> None:") : code.index("# Позу узлу задаёт не только сторож")
    ]  # noqa: E203
    assert "guard.pose_was_set()" in told and "lost.pose_was_set()" in told
    assert "STAT_ODOMETRY_PATH" in code
    # Счётчик подписчиков издателя считает и подписку самого сторожа: ждать узел по нему нельзя.
    assert "get_subscription_count" not in code and "rtabmap_listens()" in code


def test_run_command_takes_the_costmap_service_and_an_empty_name_switches_clearing_off(monkeypatch) -> None:
    seen = []
    monkeypatch.setattr(pose_keeper, "run_node", lambda arguments, ros_arguments: seen.append(arguments) or 0)
    assert pose_keeper.main(["run", "--boot", "b1"]) == 0
    assert seen[-1].clear_costmap_service == pose_keeper.DEFAULT_CLEAR_COSTMAP_SERVICE
    assert pose_keeper.main(["run", "--boot", "b1", "--clear-costmap-service", ""]) == 0
    assert seen[-1].clear_costmap_service == ""
    # Ключ есть только у узла и его обвязки: решению до запуска узла (start-pose) Nav2 не нужен.
    with pytest.raises(SystemExit):
        pose_keeper.main(["start-pose", "--clear-costmap-service", "x"])


# ── Потерялся: путь без привязки к карте (#5379) ─────────────────────────────
#
# Числа — со стенда HIL 10.12.2026 (этаж building, карта с шагом узлов 0.3 м без меток), сырьё — в #5379 и PR.

#: Исправный маршрут этажа (24 цели, 1670 обновлений узла, 688 привязок), запись проиграна через LostGuard:
#: между привязками к карте проходит самое большее столько пути (медиана 0.29 м), сторож не сказал ни строки.
MEASURED_ORDINARY_GAP_M = 0.45
#: Поза с ошибкой, которую rtabmap сам не лечит (курс +20° и +24°, сдвиг 0.3 и 0.4 м): привязок нет весь опыт,
#: самый короткий — столько пути.
MEASURED_LOST_PATH_M = 9.3
#: Езда на стенде: 0.15 м/с при обновлениях раз в секунду.
DRIVE_STEP_M = 0.15
LOST_LINE = "[pose_keeper] {} м пути без единой привязки к карте: rtabmap место не узнаёт, поза может быть неверной"
BACK_LINE = "[pose_keeper] привязка к карте вернулась: без неё пройдено {} м"
LONGEST_LINE = "[pose_keeper] наибольший путь между привязками к карте за запуск: {} м"


class Driving:
    """Робот едет по прямой шагами: каждое обновление — сдвиг вдоль X и признак привязки."""

    def __init__(self, lost, step_m: float = DRIVE_STEP_M) -> None:
        self.lost = lost
        self.step_m = step_m
        self.x = 0.0
        self.lost.on_update(Pose(self.x, 0.0, 0.0), True)

    def drive(self, updates: int, linked: bool = False, step_m: float = None) -> None:
        for _ in range(updates):
            self.x += self.step_m if step_m is None else step_m
            self.lost.on_update(Pose(self.x, 0.0, 0.0), linked)


def test_lost_threshold_sits_far_above_an_ordinary_gap_and_below_a_real_loss() -> None:
    assert pose_keeper.LOST_PATH_M >= 10 * MEASURED_ORDINARY_GAP_M
    assert pose_keeper.LOST_PATH_M < MEASURED_LOST_PATH_M
    # Строка «новый наибольший промежуток» на исправном маршруте стенда не появляется вовсе.
    assert MEASURED_ORDINARY_GAP_M < pose_keeper.LOST_NOTE_FROM_M < pose_keeper.LOST_PATH_M
    # Шаг счёта пути выше дрожания стоящего робота и ниже езды за одно обновление.
    assert MEASURED_JITTER_RANGE_M < pose_keeper.LOST_STEP_M < DRIVE_STEP_M


def test_standing_robot_is_never_lost_however_long_it_stands(capsys: pytest.CaptureFixture) -> None:
    """Стоя привязок нет ни одной, а одометрия насчитывает дрожание — час стоянки не должен стать «потерялся»."""
    lost = pose_keeper.LostGuard()
    rng = random.Random(5379)
    lost.on_update(STAND_HERE, True)
    for _ in range(3600):
        jitter = Pose(
            STAND_HERE.x + rng.uniform(-0.5, 0.5) * MEASURED_JITTER_RANGE_M,
            STAND_HERE.y + rng.uniform(-0.5, 0.5) * MEASURED_JITTER_RANGE_M,
            STAND_HERE.yaw_deg + rng.uniform(-0.5, 0.5) * MEASURED_JITTER_RANGE_DEG,
        )
        lost.on_update(jitter, False)
    assert lost.unlinked_m == 0.0
    assert guard_log(capsys) == []


def test_turn_in_place_adds_no_path(capsys: pytest.CaptureFixture) -> None:
    lost = pose_keeper.LostGuard()
    lost.on_update(STAND_HERE, True)
    for turn in range(0, 3600, 17):
        lost.on_update(Pose(STAND_HERE.x, STAND_HERE.y, (STAND_HERE.yaw_deg + turn) % 360.0 - 180.0), False)
    assert lost.unlinked_m == 0.0
    assert guard_log(capsys) == []


def test_ordinary_drive_with_bindings_is_silent(capsys: pytest.CaptureFixture) -> None:
    """Исправная езда: привязка раз в два-три обновления, промежуток не больше замеренного."""
    lost = pose_keeper.LostGuard()
    robot = Driving(lost)
    for _ in range(400):
        robot.drive(2, linked=False)
        robot.drive(1, linked=True)
    assert 3 * DRIVE_STEP_M <= MEASURED_ORDINARY_GAP_M + DRIVE_STEP_M
    assert lost.unlinked_m == 0.0
    assert guard_log(capsys) == []


def test_drive_without_bindings_is_reported_at_the_threshold_and_then_every_threshold_again(
    capsys: pytest.CaptureFixture,
) -> None:
    lost = pose_keeper.LostGuard()
    robot = Driving(lost)
    below = int(pose_keeper.LOST_PATH_M / DRIVE_STEP_M) - 1
    robot.drive(below)
    assert guard_log(capsys) == []
    robot.drive(2)
    assert guard_log(capsys) == [LOST_LINE.format("5.1")]
    # Дальше молчит до следующих пяти метров: строка на каждое обновление журнал бы забила.
    robot.drive(30)
    assert guard_log(capsys) == []
    robot.drive(5)
    assert guard_log(capsys) == [LOST_LINE.format("10.2")]


def test_binding_after_a_reported_loss_says_how_far_the_robot_went_and_starts_over(
    capsys: pytest.CaptureFixture,
) -> None:
    lost = pose_keeper.LostGuard()
    robot = Driving(lost)
    robot.drive(41)
    assert guard_log(capsys) == [LOST_LINE.format("5.1")]
    robot.drive(1, linked=True)
    assert guard_log(capsys) == [BACK_LINE.format("6.3")]
    assert (lost.unlinked_m, lost.reported_m) == (0.0, 0.0)
    # Счёт начат заново: до следующей строки — снова полный порог.
    robot.drive(30)
    assert guard_log(capsys) == []
    robot.drive(5)
    assert guard_log(capsys) == [LOST_LINE.format("5.1")]


def test_pose_given_to_the_node_starts_the_count_again(capsys: pytest.CaptureFixture) -> None:
    """Позу задал человек или метка: прежний путь без привязки к ней не относится, и сам скачок — не путь."""
    lost = pose_keeper.LostGuard()
    robot = Driving(lost)
    robot.drive(30)
    lost.pose_was_set()
    robot.x += 7.0  # поза разом в другом месте карты
    robot.drive(30)
    assert lost.unlinked_m == pytest.approx(29 * DRIVE_STEP_M)
    assert guard_log(capsys) == []


def test_long_gap_below_the_threshold_is_noted_only_when_it_is_the_new_longest(
    capsys: pytest.CaptureFixture,
) -> None:
    """Для порога на живом роботе: в журнал идёт каждый новый наибольший промежуток, а не каждый промежуток."""
    lost = pose_keeper.LostGuard()
    robot = Driving(lost)
    robot.drive(9, linked=False)
    robot.drive(1, linked=True)
    assert guard_log(capsys) == [LONGEST_LINE.format("1.5")]
    # Такой же и чуть длиннее — молчит: шаг до следующей строки LOST_NOTE_STEP_M.
    robot.drive(10, linked=False)
    robot.drive(1, linked=True)
    assert guard_log(capsys) == []
    robot.drive(13, linked=False)
    robot.drive(1, linked=True)
    assert guard_log(capsys) == [LONGEST_LINE.format("2.1")]
    # Короткие промежутки исправной езды в журнал не идут никогда.
    robot.drive(3, linked=False)
    robot.drive(1, linked=True)
    assert guard_log(capsys) == []


def test_first_update_only_sets_the_starting_point() -> None:
    lost = pose_keeper.LostGuard()
    lost.on_update(Pose(40.0, -3.0, 10.0), False)
    assert lost.unlinked_m == 0.0 and lost.anchor == Pose(40.0, -3.0, 10.0)


def test_node_feeds_the_lost_guard_in_localization_only() -> None:
    code = inspect.getsource(pose_keeper.run_node)
    # При съёмке карты привязок по соседству может не быть вовсе: «потерялся» там не определён.
    assert "lost = LostGuard() if arguments.start_mode == MODE_LOCALIZATION else None" in code
    # Привязка — обновление, в котором узел отдал поправку map → odom.
    assert "lost.on_update(pose, correction is not None)" in code


# ── Решение на старте ────────────────────────────────────────────────────────

DB = "/maps/rtabmap.db"
STAMP = "3367937:14073856:1796845211973699675"
RECORDED = Pose(4.0, -2.0, 90.0)
NODE_ELSEWHERE = Pose(0.5, 0.1, 3.0)


def recorded_state(**changes) -> State:
    values = dict(
        boot="previous", pose_x=RECORDED.x, pose_y=RECORDED.y, pose_yaw_deg=RECORDED.yaw_deg, db=DB, db_stamp=STAMP
    )
    values.update(changes)
    return State(**values)


def test_interrupted_session_gives_the_recorded_pose_back() -> None:
    restore, reason = pose_keeper.decide(recorded_state(), "localization", DB, STAMP, NODE_ELSEWHERE)
    assert restore
    assert "не менялся" in reason and "оборван" in reason


@pytest.mark.parametrize(
    "state,start_mode,database,stamp,node_pose,why",
    [
        (None, "localization", DB, STAMP, NODE_ELSEWHERE, "файла с позой нет"),
        (recorded_state(pose_x=None), "localization", DB, STAMP, NODE_ELSEWHERE, "в файле нет позы"),
        # Старт в mapping: узел начинает новую карту, чужая поза ему не нужна.
        (recorded_state(), "mapping", DB, STAMP, NODE_ELSEWHERE, "старт в режиме mapping"),
        # Запись сделана на другой карте.
        (recorded_state(), "localization", "/maps/sklad.db", STAMP, NODE_ELSEWHERE, "для другой базы"),
        (recorded_state(), "localization", DB, None, NODE_ELSEWHERE, "не читается"),
        # Штатная остановка: узел дописал базу, время изменения другое.
        (recorded_state(), "localization", DB, "3367937:14073856:1796845999000000000", NODE_ELSEWHERE, "менялся"),
        # Файл базы подменили: другой inode.
        (recorded_state(), "localization", DB, "42:14073856:1796845211973699675", NODE_ELSEWHERE, "менялся"),
        # Робот после обрыва там же, где его остановили штатно: трогать нечего.
        (recorded_state(), "localization", DB, STAMP, Pose(4.03, -2.02, 91.0), "совпадает"),
    ],
)
def test_recorded_pose_is_not_given_back(state, start_mode, database, stamp, node_pose, why) -> None:
    restore, reason = pose_keeper.decide(state, start_mode, database, stamp, node_pose)
    assert not restore
    assert why in reason


@pytest.mark.parametrize(
    "node_pose,expected",
    [
        (Pose(RECORDED.x + 0.10, RECORDED.y, RECORDED.yaw_deg), False),  # ровно порог — ещё «совпадает»
        (Pose(RECORDED.x + 0.11, RECORDED.y, RECORDED.yaw_deg), True),
        (Pose(RECORDED.x, RECORDED.y, RECORDED.yaw_deg + 5.0), False),
        (Pose(RECORDED.x, RECORDED.y, RECORDED.yaw_deg + 5.1), True),
        (Pose(RECORDED.x, RECORDED.y, RECORDED.yaw_deg - 180.0), True),
    ],
)
def test_restore_threshold_edges(node_pose, expected) -> None:
    restore, _reason = pose_keeper.decide(recorded_state(), "localization", DB, STAMP, node_pose)
    assert restore is expected


# ── Поза до запуска узла ─────────────────────────────────────────────────────
# Основной путь: start_rtabmap.sh спрашивает start-pose и передаёт позу узлу аргументом launch initial_pose.
# Через тему поза приходит после первого обновления узла, и Nav2 успевает нарисовать препятствия не там.


def test_untouched_database_makes_the_record_trusted_without_asking_the_node() -> None:
    pose, reason = pose_keeper.trusted_record(recorded_state(), "localization", DB, STAMP)
    assert pose == RECORDED
    assert "не менялся" in reason and "оборван" in reason


@pytest.mark.parametrize(
    "state,start_mode,database,stamp,why",
    [
        (None, "localization", DB, STAMP, "файла с позой нет"),
        (recorded_state(pose_yaw_deg=None), "localization", DB, STAMP, "в файле нет позы"),
        (recorded_state(), "mapping", DB, STAMP, "старт в режиме mapping"),
        (recorded_state(), "localization", "/maps/sklad.db", STAMP, "для другой базы"),
        (recorded_state(), "localization", DB, None, "не читается"),
        (recorded_state(), "localization", DB, "3367937:14073856:1796845999000000000", "менялся"),
    ],
)
def test_record_is_not_trusted(state, start_mode, database, stamp, why) -> None:
    pose, reason = pose_keeper.trusted_record(state, start_mode, database, stamp)
    assert pose is None
    assert why in reason


def test_launch_pose_is_six_numbers_with_the_heading_in_radians() -> None:
    assert pose_keeper.launch_pose(Pose(-3.5, 2.25, -90.0)) == "-3.500000 2.250000 0.000000 0.000000 0.000000 -1.570796"
    text = pose_keeper.launch_pose(Pose(4.3990445, 3.5129771, 99.24324))
    x, y, z, roll, pitch, yaw = (float(value) for value in text.split(" "))
    assert (z, roll, pitch) == (0.0, 0.0, 0.0)
    # Шесть знаков после запятой: микрон и доля угловой секунды — точнее записанной позы.
    assert x == pytest.approx(4.3990445, abs=1e-6) and y == pytest.approx(3.5129771, abs=1e-6)
    assert yaw == pytest.approx(math.radians(99.24324), abs=1e-6)
    assert all(len(value.split(".")[1]) == 6 for value in text.split(" "))


def test_start_pose_command_prints_the_pose_only_for_a_trusted_record(
    tmp_path: Path, capsys: pytest.CaptureFixture
) -> None:
    database = tmp_path / "rtabmap.db"
    database.write_bytes(b"map")
    state = tmp_path / ".last_pose.json"
    arguments = [
        "--state",
        str(state),
        "--active-db-state",
        str(tmp_path / ".active_db"),
        "--default-db",
        str(database),
    ]

    assert pose_keeper.main(["start-pose", *arguments]) == 0
    captured = capsys.readouterr()
    assert captured.out == "" and "файла с позой нет" in captured.err

    recorded = recorded_state(db=str(database), db_stamp=pose_keeper.db_stamp(str(database)))
    pose_keeper.save_state(str(state), recorded)
    assert pose_keeper.main(["start-pose", *arguments]) == 0
    captured = capsys.readouterr()
    assert captured.out == pose_keeper.launch_pose(RECORDED) + "\n"  # на stdout — только поза: её читает скрипт
    assert "начальная поза узлу" in captured.err

    assert pose_keeper.main(["start-pose", *arguments, "--start-mode", "mapping"]) == 0
    assert capsys.readouterr().out == ""

    with open(database, "ab") as handle:  # узел закрылся штатно и дописал базу
        handle.write(b"last pose")
    assert pose_keeper.main(["start-pose", *arguments]) == 0
    captured = capsys.readouterr()
    assert captured.out == "" and "менялся" in captured.err


def test_stamp_and_restamp_commands_carry_the_record_over_a_repair(
    tmp_path: Path, capsys: pytest.CaptureFixture
) -> None:
    database = tmp_path / "rtabmap.db"
    database.write_bytes(b"map")
    state = tmp_path / ".last_pose.json"
    pose_keeper.save_state(str(state), recorded_state(db=str(database), db_stamp=pose_keeper.db_stamp(str(database))))
    start_pose_arguments = [
        "start-pose",
        "--state",
        str(state),
        "--active-db-state",
        str(tmp_path / ".active_db"),
        "--default-db",
        str(database),
    ]

    assert pose_keeper.main(["stamp", str(database)]) == 0
    was = capsys.readouterr().out
    assert was == pose_keeper.db_stamp(str(database)) + "\n"  # на stdout — только отпечаток: его читает скрипт
    was = was.strip()
    assert pose_keeper.main(["stamp", str(tmp_path / "missing.db")]) == 0
    assert capsys.readouterr().out == "\n"

    # Базу чинить не пришлось: переносить нечего, в журнале ни строки.
    restamp = ["restamp", "--state", str(state), "--db", str(database), "--was", was]
    assert pose_keeper.main(restamp) == 0
    captured = capsys.readouterr()
    assert captured.out == "" and captured.err == ""

    with open(database, "ab") as handle:  # починка дописала обратные строки связей
        handle.write(b"reverse links")
    assert pose_keeper.main(start_pose_arguments) == 0
    assert capsys.readouterr().out == ""
    assert pose_keeper.main(restamp) == 0
    captured = capsys.readouterr()
    assert captured.out == "" and "перенесена" in captured.err
    assert pose_keeper.load_state(str(state)).db_stamp == pose_keeper.db_stamp(str(database))
    assert pose_keeper.main(start_pose_arguments) == 0
    assert capsys.readouterr().out == pose_keeper.launch_pose(RECORDED) + "\n"

    # Повторный вызов с прежним отпечатком ничего не меняет и молчит.
    assert pose_keeper.main(restamp) == 0
    captured = capsys.readouterr()
    assert captured.out == "" and captured.err == ""


# ── Когда поза пишется ───────────────────────────────────────────────────────


def test_first_pose_is_written_at_once() -> None:
    recorder = pose_keeper.Recorder()
    assert recorder.feed(Pose(1.0, 1.0, 0.0)) == Pose(1.0, 1.0, 0.0)


def test_standing_robot_writes_the_median_once_and_then_nothing() -> None:
    recorder = pose_keeper.Recorder()
    generator = random.Random(5323)
    written = []
    for _ in range(600):  # десять минут стоя
        pose = Pose(
            1.857 + generator.gauss(0.0, MEASURED_JITTER_SIGMA_M),
            0.323 + generator.gauss(0.0, MEASURED_JITTER_SIGMA_M),
            -12.2 + generator.gauss(0.0, MEASURED_JITTER_SIGMA_DEG),
        )
        result = recorder.feed(pose)
        if result is not None:
            written.append(result)
    # Первая поза и медиана пяти обновлений — всё: дрожание оценки на диск не пишется.
    assert len(written) == 2
    moved, turned = written[1].distance_to(Pose(1.857, 0.323, -12.2))
    assert moved < 0.02 and turned < 1.0


def test_moving_robot_is_never_further_than_the_threshold_from_the_record() -> None:
    recorder = pose_keeper.Recorder()
    writes = 0
    for step in range(200):  # 2 см на обновление по дуге
        pose = Pose(0.02 * step, 0.001 * step * step / 10.0, 0.4 * step)
        if recorder.feed(pose) is not None:
            writes += 1
        moved, turned = pose.distance_to(recorder.recorded)
        assert moved < pose_keeper.RECORD_MOVE_M and turned < pose_keeper.RECORD_TURN_DEG
    assert writes > 50


def test_turn_in_place_is_written() -> None:
    recorder = pose_keeper.Recorder()
    recorder.start_from(Pose(1.0, 1.0, 0.0))
    assert recorder.feed(Pose(1.0, 1.0, 1.9)) is None
    assert recorder.feed(Pose(1.0, 1.0, 2.0)) == Pose(1.0, 1.0, 2.0)


def test_robot_that_stopped_again_gets_a_fresh_median() -> None:
    recorder = pose_keeper.Recorder()
    recorder.start_from(Pose(0.0, 0.0, 0.0))
    assert recorder.feed(Pose(1.0, 0.0, 0.0)) == Pose(1.0, 0.0, 0.0)  # поехал
    results = [recorder.feed(Pose(1.0 + 0.004 * index, 0.0, 0.1 * index)) for index in range(5)]
    # В окно из пяти обновлений входит последнее обновление хода: медиана пишется на четвёртом обновлении стоя.
    assert results[:3] == [None, None, None]
    settled = [result for result in results if result is not None]
    assert len(settled) == 1
    assert settled[0].x == pytest.approx(1.004, abs=0.004)
    assert recorder.feed(Pose(1.01, 0.0, 0.2)) is None  # стоит дальше — больше не пишем


def test_median_heading_survives_the_180_degree_seam() -> None:
    middle = pose_keeper.median_pose([Pose(0, 0, 179.0), Pose(0, 0, -179.5), Pose(0, 0, 179.8)])
    assert abs(abs(middle.yaw_deg) - 179.8) < 1e-6


# ── Файл сторожа ─────────────────────────────────────────────────────────────


def slot_with(body: str) -> bytes:
    """Ячейка с верной контрольной суммой и произвольным содержимым — как её записал бы другой писатель."""
    raw = body.encode("utf-8")
    line = b"%08x " % zlib.crc32(raw) + raw
    return line + b" " * (pose_keeper.SLOT_BYTES - len(line) - 1) + b"\n"


EMPTY_SLOT = b" " * (pose_keeper.SLOT_BYTES - 1) + b"\n"
GOOD_RECORD = '{"version": 1, "seq": 7, "pose_x": 1, "pose_y": 2, "pose_yaw_deg": 3}'


def test_state_survives_a_round_trip_and_leaves_no_temporary_file(tmp_path: Path) -> None:
    path = tmp_path / ".last_pose.json"
    state = recorded_state(ref_id=3380, written_at="2026-12-09T20:27:29Z")
    assert pose_keeper.save_state(str(path), state)
    assert pose_keeper.load_state(str(path)) == state
    assert sorted(entry.name for entry in tmp_path.iterdir()) == [".last_pose.json"]
    # Две ячейки по блоку; файл читается глазами: строка на ячейку, в первой — запись.
    raw = path.read_bytes()
    assert len(raw) == pose_keeper.SLOTS * pose_keeper.SLOT_BYTES
    first, second = raw.decode("utf-8").splitlines()
    assert json.loads(first.split(" ", 1)[1])["pose_x"] == RECORDED.x
    assert second.strip() == ""


def test_each_write_goes_over_the_older_slot_and_the_file_never_grows(tmp_path: Path) -> None:
    path = tmp_path / ".last_pose.json"
    for index in range(1, 8):
        assert pose_keeper.save_state(str(path), recorded_state(pose_x=float(index)))
        assert pose_keeper.load_state(str(path)).pose_x == float(index)
        assert path.stat().st_size == pose_keeper.SLOTS * pose_keeper.SLOT_BYTES
        slots = pose_keeper.read_slots(str(path))
        if index > 1:
            # В файле всегда две последние записи: новая легла поверх более старой.
            assert sorted(slot[1].pose_x for slot in slots) == [float(index - 1), float(index)]
            assert sorted(slot[0] for slot in slots) == [index - 1, index]
    assert sorted(entry.name for entry in tmp_path.iterdir()) == [".last_pose.json"]


@pytest.mark.parametrize("torn", ["zeros", "half", "flipped_bit"])
def test_write_cut_by_power_loss_leaves_the_previous_pose(tmp_path: Path, torn: str) -> None:
    path = tmp_path / ".last_pose.json"
    for index in (1, 2, 3):
        pose_keeper.save_state(str(path), recorded_state(pose_x=float(index)))
    raw = bytearray(path.read_bytes())
    slots = pose_keeper.read_slots(str(path))
    newest = 0 if slots[0][0] > slots[1][0] else 1
    begin = newest * pose_keeper.SLOT_BYTES
    if torn == "zeros":
        raw[begin : begin + pose_keeper.SLOT_BYTES] = bytes(pose_keeper.SLOT_BYTES)
    elif torn == "half":  # половина ячейки — от записи, которую оборвали
        raw[begin + 60 : begin + pose_keeper.SLOT_BYTES] = bytes(pose_keeper.SLOT_BYTES - 60)
    else:
        raw[begin + 40] ^= 0x01
    path.write_bytes(bytes(raw))
    assert pose_keeper.load_state(str(path)).pose_x == 2.0
    # Следующая запись ложится в испорченную ячейку, целая остаётся.
    assert pose_keeper.save_state(str(path), recorded_state(pose_x=4.0))
    assert sorted(slot[1].pose_x for slot in pose_keeper.read_slots(str(path))) == [2.0, 4.0]


BROKEN_FILES = {
    "пустой файл": b"",
    "обрывок": b"{",
    "один JSON, не две ячейки": b'{"version": 1, "pose_x": 1, "pose_y": 2, "pose_yaw_deg": 3}\n',
    "две пустые ячейки": EMPTY_SLOT + EMPTY_SLOT,
    "нули": bytes(2 * 4096),
    "не объект": slot_with("[]") + EMPTY_SLOT,
    "чужая версия": slot_with(GOOD_RECORD.replace('"version": 1', '"version": 99')) + EMPTY_SLOT,
    "номер строкой": slot_with(GOOD_RECORD.replace('"seq": 7', '"seq": "7"')) + EMPTY_SLOT,
    "NaN в позе": slot_with(GOOD_RECORD.replace('"pose_x": 1', '"pose_x": NaN')) + EMPTY_SLOT,
    "поза строкой": slot_with(GOOD_RECORD.replace('"pose_x": 1', '"pose_x": "1.0"')) + EMPTY_SLOT,
    "поза булева": slot_with(GOOD_RECORD.replace('"pose_x": 1', '"pose_x": true')) + EMPTY_SLOT,
    "база числом": slot_with(GOOD_RECORD[:-1] + ', "db": 7}') + EMPTY_SLOT,
    "сумма не та": b"00000000 " + slot_with(GOOD_RECORD)[9:] + EMPTY_SLOT,
}


@pytest.mark.parametrize("content", list(BROKEN_FILES.values()), ids=list(BROKEN_FILES))
def test_broken_state_file_is_no_record(tmp_path: Path, content: bytes) -> None:
    path = tmp_path / ".last_pose.json"
    path.write_bytes(content)
    assert pose_keeper.load_state(str(path)) is None
    # И такой файл не мешает писать дальше: чужой формат заменяется, пустые ячейки заполняются.
    assert pose_keeper.save_state(str(path), recorded_state())
    assert pose_keeper.load_state(str(path)).pose == RECORDED
    assert path.stat().st_size == pose_keeper.SLOTS * pose_keeper.SLOT_BYTES


def test_missing_state_file_is_no_record(tmp_path: Path) -> None:
    assert pose_keeper.load_state(str(tmp_path / "нет.json")) is None


def test_unknown_fields_of_a_newer_writer_are_ignored(tmp_path: Path) -> None:
    path = tmp_path / ".last_pose.json"
    path.write_bytes(slot_with(GOOD_RECORD[:-1] + ', "later": "x"}') + EMPTY_SLOT)
    assert pose_keeper.load_state(str(path)).pose == Pose(1, 2, 3)


def test_failed_write_is_reported_not_raised(tmp_path: Path) -> None:
    assert pose_keeper.save_state(str(tmp_path / "нет_каталога" / ".last_pose.json"), State()) is False


def test_record_fits_the_slot_with_room_to_spare() -> None:
    longest = recorded_state(
        boot="f" * 32,
        pose_x=-123.45678901234567,
        pose_y=-123.45678901234567,
        pose_yaw_deg=-179.99999999999997,
        db="/maps/" + "очень-длинное-имя-места-" * 8 + ".db",
        db_stamp="18446744073709551615:9223372036854775807:1796851875137499365",
        ref_id=2**31,
        written_at="2026-12-09T21:40:48Z",
    )
    line = pose_keeper.encode_slot(longest, 2**40).rstrip(b" \n")
    assert len(line) < pose_keeper.SLOT_BYTES // 2
    assert len(pose_keeper.encode_slot(longest, 1)) == pose_keeper.SLOT_BYTES


def test_database_stamp_follows_every_change_of_the_file(tmp_path: Path) -> None:
    database = tmp_path / "rtabmap.db"
    assert pose_keeper.db_stamp(str(database)) is None
    database.write_bytes(b"map")
    first = pose_keeper.db_stamp(str(database))
    assert first == pose_keeper.db_stamp(str(database))  # чтение отпечаток не меняет

    with open(database, "ab") as handle:  # узел дописал базу
        handle.write(b"pose")
    grown = pose_keeper.db_stamp(str(database))
    assert grown != first

    status = database.stat()  # запись того же размера: меняется только время
    os.utime(database, ns=(status.st_atime_ns, status.st_mtime_ns + 1_000_000))
    touched = pose_keeper.db_stamp(str(database))
    assert touched != grown

    (tmp_path / "other.db").write_bytes(b"another map")  # файл базы подменили другой картой
    os.replace(tmp_path / "other.db", database)
    assert pose_keeper.db_stamp(str(database)) != touched


def test_active_database_is_the_recorded_one_or_the_service_default(tmp_path: Path) -> None:
    record = tmp_path / ".active_db"
    assert pose_keeper.active_db(str(record), DB) == DB
    record.write_text("\n", encoding="utf-8")
    assert pose_keeper.active_db(str(record), DB) == DB
    record.write_text("/maps/sklad.db\n", encoding="utf-8")
    assert pose_keeper.active_db(str(record), DB) == "/maps/sklad.db"


# ── Сценарии целиком ─────────────────────────────────────────────────────────


class Robot:
    """Каталог карт с базой и «узел rtabmap»: помнит отданные ему позы."""

    def __init__(self, directory: Path) -> None:
        self.directory = directory
        self.database = directory / "rtabmap.db"
        self.database.write_bytes(b"map")
        self.state = directory / ".last_pose.json"
        self.received: list = []
        self.boots = 0

    def boot(self, start_mode: str = "localization", boot: str | None = None):
        """Новый запуск контейнера: свежий сторож со своей меткой."""
        self.boots += 1
        return pose_keeper.Keeper(
            str(self.state),
            boot or f"boot-{self.boots}",
            start_mode,
            str(self.directory / ".active_db"),
            str(self.database),
            self.received.append,
        )

    def close_gracefully(self) -> None:
        """Штатное закрытие узла: он дописывает базу."""
        with open(self.database, "ab") as handle:
            handle.write(b"last pose")

    def recorded(self) -> State:
        return pose_keeper.load_state(str(self.state))


@pytest.fixture
def robot(tmp_path: Path) -> Robot:
    return Robot(tmp_path)


HOME = Pose(0.0, 0.0, 0.0)  # где робота в последний раз остановили штатно
PARKED = Pose(6.2, -1.4, 135.0)  # куда он уехал и где встал


def drive(keeper, start: Pose, end: Pose, updates: int = 30) -> None:
    """Проехать от ``start`` до ``end`` и постоять: по обновлению в секунду."""
    for index in range(1, updates + 1):
        share = index / updates
        keeper.on_update(
            Pose(
                start.x + (end.x - start.x) * share,
                start.y + (end.y - start.y) * share,
                start.yaw_deg + (end.yaw_deg - start.yaw_deg) * share,
            ),
            ref_id=index,
        )
    for index in range(pose_keeper.STILL_SAMPLES + 1):
        keeper.on_update(end, ref_id=updates + index)


def test_first_start_only_records(robot: Robot) -> None:
    keeper = robot.boot()
    keeper.on_update(HOME, ref_id=1)
    assert robot.received == []
    state = robot.recorded()
    assert state.pose == HOME and state.boot == "boot-1"
    assert state.db == str(robot.database) and state.db_stamp == pose_keeper.db_stamp(str(robot.database))


def test_power_cut_gives_the_parked_pose_back(robot: Robot, capsys: pytest.CaptureFixture) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    assert robot.recorded().pose == PARKED
    # Обрыв питания: узел базу не дописал. После включения он поднимается там, где его остановили штатно.
    second = robot.boot()
    second.on_update(HOME, ref_id=1)
    assert robot.received == [PARKED]
    assert robot.recorded().boot == "boot-1"  # пока узел позу не подтвердил, запись прошлого запуска цела
    # Узел принял позу: дальше он сообщает её с обычным дрожанием.
    second.on_update(Pose(PARKED.x + 0.01, PARKED.y - 0.01, PARKED.yaw_deg + 0.3), ref_id=2)
    assert robot.received == [PARKED]
    assert robot.recorded().boot == "boot-2"
    assert "поза восстановлена" in capsys.readouterr().err


def test_node_that_got_the_pose_at_start_is_left_alone(robot: Robot, capsys: pytest.CaptureFixture) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    # Обрыв. Стартовый скрипт спросил start-pose и передал позу узлу до запуска: узел поднялся уже в ней.
    database, stamp = str(robot.database), pose_keeper.db_stamp(str(robot.database))
    given, _reason = pose_keeper.trusted_record(robot.recorded(), "localization", database, stamp)
    assert given == PARKED
    second = robot.boot()
    second.on_update(Pose(PARKED.x + 0.004, PARKED.y - 0.003, PARKED.yaw_deg + 0.2), ref_id=1)
    assert robot.received == []  # через тему отдавать нечего
    assert "совпадает с записанной" in capsys.readouterr().err
    assert robot.recorded().boot == "boot-2"


def test_graceful_stop_leaves_the_node_pose_alone(robot: Robot, capsys: pytest.CaptureFixture) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    robot.close_gracefully()
    # Узел поднялся со своей позой из базы; даже если она не та, что в записи, сторож её не трогает.
    second = robot.boot()
    second.on_update(Pose(PARKED.x + 0.5, PARKED.y, PARKED.yaw_deg), ref_id=1)
    assert robot.received == []
    assert "файл базы менялся после записи позы" in capsys.readouterr().err
    assert robot.recorded().pose == Pose(PARKED.x + 0.5, PARKED.y, PARKED.yaw_deg)


def test_power_cut_where_the_robot_was_stopped_gracefully_changes_nothing(robot: Robot) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    second = robot.boot()
    second.on_update(Pose(0.02, -0.01, 0.4), ref_id=1)
    assert robot.received == []


def test_second_power_cut_before_the_keeper_decided_still_restores(robot: Robot) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    robot.boot()  # включили и выключили раньше, чем узел дал первое обновление
    third = robot.boot()
    third.on_update(HOME, ref_id=1)
    assert robot.received == [PARKED]


def test_power_cut_in_the_middle_of_a_restore_restores_again(robot: Robot) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    second = robot.boot()
    second.on_update(HOME, ref_id=1)  # позу отдал, подтверждения не дождался — снова обрыв
    third = robot.boot()
    third.on_update(HOME, ref_id=1)
    assert robot.received == [PARKED, PARKED]


def test_every_power_cut_in_a_row_restores_the_same_pose(robot: Robot) -> None:
    # Робота выключают тумблером каждый раз: узел базу не дописывает никогда.
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    for _ in range(3):
        keeper = robot.boot()
        keeper.on_update(HOME, ref_id=1)
        keeper.on_update(PARKED, ref_id=2)
        drive(keeper, PARKED, PARKED, updates=3)
    assert robot.received == [PARKED, PARKED, PARKED]


# Починка базы на старте (#5397). repair_unclosed_db.py достраивает базу, которую узел не успел закрыть, и этим
# меняет её файл. Позу в базе починка не трогает: запись сторожа остаётся верной, и стартовый скрипт переносит её
# на новый отпечаток файла (carry_record). Без переноса записи не поверили бы на следующем же старте.


def repair_at_start(robot: Robot) -> None:
    """Починка на старте контейнера дописала в базу обратные строки связей."""
    with open(robot.database, "ab") as handle:
        handle.write(b"reverse links")


def start_pose(robot: Robot):
    """Поза, которую стартовый скрипт получил бы от ``start-pose``; ``None`` — записи не верят."""
    database = str(robot.database)
    recorded, _reason = pose_keeper.trusted_record(
        robot.recorded(), "localization", database, pose_keeper.db_stamp(database)
    )
    return recorded


def test_second_power_cut_after_a_start_that_repaired_the_database_still_restores(robot: Robot) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    before = robot.recorded()
    # Обрыв питания. Стартовый скрипт: поза узлу, отпечаток базы, починка, перенос записи.
    assert start_pose(robot) == PARKED
    was = pose_keeper.db_stamp(str(robot.database))
    repair_at_start(robot)
    assert start_pose(robot) is None  # без переноса: файл базы уже не тот, что в записи
    carried, reason = pose_keeper.carry_record(str(robot.state), str(robot.database), was)
    assert carried and "перенесена" in reason
    # Второй обрыв — раньше, чем узел дал сторожу первое обновление.
    assert start_pose(robot) == PARKED
    after = robot.recorded()
    assert after.db_stamp == pose_keeper.db_stamp(str(robot.database))
    # Переносится только отпечаток: поза, запуск, узел графа и время записи — прежние.
    assert (after.pose, after.boot, after.ref_id, after.written_at) == (
        before.pose,
        before.boot,
        before.ref_id,
        before.written_at,
    )


def test_node_that_missed_the_start_pose_after_a_repair_gets_it_through_the_topic(robot: Robot) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    was = pose_keeper.db_stamp(str(robot.database))
    repair_at_start(robot)
    assert pose_keeper.carry_record(str(robot.state), str(robot.database), was)[0]
    # Узел аргумент initial_pose не принял и поднялся там, где его остановили штатно: запасной путь цел.
    second = robot.boot()
    second.on_update(HOME, ref_id=1)
    assert robot.received == [PARKED]


def test_record_is_not_carried_when_the_node_closed_the_database_after_it(robot: Robot) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    robot.close_gracefully()  # в базе поза новее записанной
    was = pose_keeper.db_stamp(str(robot.database))
    repair_at_start(robot)
    untouched = robot.state.read_bytes()
    carried, reason = pose_keeper.carry_record(str(robot.state), str(robot.database), was)
    assert not carried and "не совпадал" in reason
    assert robot.state.read_bytes() == untouched
    assert start_pose(robot) is None


def test_record_is_not_carried_without_a_repair_or_without_a_record(robot: Robot) -> None:
    database = str(robot.database)
    was = pose_keeper.db_stamp(database)
    # Первый старт робота: записи ещё нет.
    assert pose_keeper.carry_record(str(robot.state), database, was) == (False, "записи позы нет")
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    untouched = robot.state.read_bytes()
    # Базу чинить не пришлось: файл тот же, файл сторожа не переписывается.
    carried, reason = pose_keeper.carry_record(str(robot.state), database, was)
    assert not carried and "не менялся" in reason
    # Отпечаток до починки взять не удалось.
    carried, reason = pose_keeper.carry_record(str(robot.state), database, "")
    assert not carried and "не совпадал" in reason
    # Запись сделана на другой карте.
    carried, reason = pose_keeper.carry_record(str(robot.state), "/maps/sklad.db", was)
    assert not carried and "для другой базы" in reason
    # Файл базы пропал.
    carried, reason = pose_keeper.carry_record(str(robot.state), database, was, stamp=lambda _path: None)
    assert not carried and "не читается" in reason
    assert robot.state.read_bytes() == untouched


def test_carried_record_that_cannot_be_written_is_reported(robot: Robot, monkeypatch) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    was = pose_keeper.db_stamp(str(robot.database))
    repair_at_start(robot)
    monkeypatch.setattr(pose_keeper, "save_state", lambda _path, _state: False)
    arguments = ["restamp", "--state", str(robot.state), "--db", str(robot.database), "--was", was]
    assert pose_keeper.main(arguments) == 1


def test_mapping_start_never_gets_a_pose(robot: Robot) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    second = robot.boot(start_mode="mapping")
    second.on_update(HOME, ref_id=1)
    assert robot.received == []


def test_pose_of_another_map_is_not_used(robot: Robot) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    other = robot.directory / "sklad.db"
    other.write_bytes(b"another map")
    (robot.directory / ".active_db").write_text(str(other) + "\n", encoding="utf-8")
    second = robot.boot()
    second.on_update(HOME, ref_id=1)
    assert robot.received == []
    assert robot.recorded().db == str(other)


def test_node_that_ignores_the_pose_is_asked_again_and_then_reported(
    robot: Robot, capsys: pytest.CaptureFixture
) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    second = robot.boot()
    for index in range(pose_keeper.RESTORE_CONFIRM_UPDATES + 1):
        second.on_update(HOME, ref_id=index)
    repeats = (pose_keeper.RESTORE_CONFIRM_UPDATES - 1) // pose_keeper.RESTORE_REPEAT_UPDATES
    assert robot.received == [PARKED] * (1 + repeats)
    assert "ОШИБКА: узел позу не принял" in capsys.readouterr().err
    # Дальше пишется то, что сообщает узел, и позу ему больше не отдают.
    assert robot.recorded().pose == HOME
    drive(second, HOME, Pose(1.0, 0.0, 0.0), updates=10)
    assert robot.received == [PARKED] * (1 + repeats)


def test_restore_is_dropped_when_the_robot_already_moves(robot: Robot, capsys: pytest.CaptureFixture) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    second = robot.boot()
    second.on_update(HOME, ref_id=1)
    # Узел позу принял, но робот уже едет: следующее обновление — в 0.3 м от записанной. Повтор отбросил бы его.
    moving = Pose(PARKED.x + 0.3, PARKED.y, PARKED.yaw_deg)
    for index in range(pose_keeper.RESTORE_CONFIRM_UPDATES + 2):
        second.on_update(Pose(moving.x + 0.3 * index, moving.y, moving.yaw_deg), ref_id=2 + index)
    assert robot.received == [PARKED]
    assert "позу больше не отдаю" in capsys.readouterr().err


def test_keeper_restarted_within_one_container_start_never_restores(
    robot: Robot, capsys: pytest.CaptureFixture
) -> None:
    first = robot.boot(boot="same-container")
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    # Узел сторожа упал и поднят обвязкой, робот за это время уехал на два метра. Узел rtabmap не перезапускался:
    # вернуть ему записанную позу значило бы отбросить локализацию назад.
    away = Pose(PARKED.x - 2.0, PARKED.y, PARKED.yaw_deg)
    again = robot.boot(boot="same-container")
    again.on_update(away, ref_id=50)
    assert robot.received == []
    assert robot.recorded().pose == away
    assert "перезапущен в том же запуске" in capsys.readouterr().err


def test_standing_robot_follows_a_database_that_is_being_written(robot: Robot) -> None:
    # Съёмка карты: узел пишет базу, робот стоит. Запись позы обязана нести нынешний отпечаток —
    # иначе после обрыва ей не поверили бы.
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    robot.close_gracefully()  # база изменилась при живом узле
    assert robot.recorded().db_stamp != pose_keeper.db_stamp(str(robot.database))
    first.on_update(PARKED, ref_id=99)
    assert robot.recorded().db_stamp == pose_keeper.db_stamp(str(robot.database))
    assert robot.recorded().pose == PARKED
    second = robot.boot()
    second.on_update(HOME, ref_id=1)
    assert robot.received == [PARKED]


def test_unwritable_state_is_reported_once_and_recovers(tmp_path: Path, capsys: pytest.CaptureFixture) -> None:
    database = tmp_path / "rtabmap.db"
    database.write_bytes(b"map")
    missing = tmp_path / "later"
    keeper = pose_keeper.Keeper(
        str(missing / ".last_pose.json"), "boot-1", "localization", str(tmp_path / ".active_db"), str(database), print
    )
    for index in range(5):
        keeper.on_update(Pose(0.1 * index, 0.0, 0.0), ref_id=index)
    errors = capsys.readouterr().err
    assert errors.count("ОШИБКА: не могу записать") == 1
    missing.mkdir()
    keeper.on_update(Pose(0.4, 0.0, 0.0), ref_id=6)  # стоит на месте: пишется из-за неудачи прошлой записи
    assert pose_keeper.load_state(str(missing / ".last_pose.json")).pose is not None
    assert "снова идёт" in capsys.readouterr().err


# ── Обвязка ──────────────────────────────────────────────────────────────────


class FakeChild:
    """Подставной узел: ``poll`` отдаёт код выхода после заданного числа опросов."""

    def __init__(self, polls: int, code: int) -> None:
        self.polls = polls
        self.code = code
        self.returncode = None
        self.terminated = 0
        self.killed = 0

    def poll(self):
        if self.polls > 0:
            self.polls -= 1
            return None
        self.returncode = self.code
        return self.code

    def terminate(self) -> None:
        self.terminated += 1

    def kill(self) -> None:
        self.killed += 1
        self.polls = 0


def run_supervise(lifetimes: list, **options):
    """Прогнать ``supervise`` на подставных узлах: каждый живёт заданное число опросов. Вернуть паузы и журнал."""
    now = [0.0]
    naps: list = []
    lines: list = []
    children = [FakeChild(polls, 1) for polls in lifetimes]
    feed = iter(children)

    def sleep(seconds: float) -> None:
        now[0] += seconds
        naps.append(seconds)

    handlers = {number: signal.getsignal(number) for number in (signal.SIGTERM, signal.SIGINT)}
    try:
        code = pose_keeper.supervise(
            ["node"],
            rounds=len(lifetimes),
            popen=lambda command: next(feed),
            clock=lambda: now[0],
            sleep=sleep,
            log=lines.append,
            **options,
        )
    finally:
        for number, handler in handlers.items():
            signal.signal(number, handler)
    return code, lines, children


def pauses(lines: list) -> list:
    return [int(line.rsplit("через ", 1)[1].split()[0]) for line in lines]


def test_supervisor_restarts_a_node_that_exits() -> None:
    code, lines, _children = run_supervise([0, 0, 0])
    assert code == 0
    assert len(lines) == 3
    assert all("узел сторожа вышел с кодом 1" in line for line in lines)


def test_pause_doubles_for_a_node_that_dies_at_once_up_to_the_ceiling() -> None:
    _code, lines, _children = run_supervise([0] * 9)
    assert pauses(lines) == [10, 20, 40, 80, 160, 320, 600, 600, 600]


def test_node_that_lived_long_starts_again_from_the_first_pause() -> None:
    long_life = int(pose_keeper.RESPAWN_HEALTHY_S / pose_keeper.SUPERVISE_POLL_S) + 1
    _code, lines, _children = run_supervise([0, 0, long_life, 0])
    assert pauses(lines) == [10, 20, 10, 20]


def test_supervise_command_hands_the_node_one_boot_mark_and_the_same_arguments(monkeypatch) -> None:
    seen = {}

    def fake_supervise(command):
        seen["command"] = list(command)
        return 0

    monkeypatch.setattr(pose_keeper, "supervise", fake_supervise)
    arguments = ["--state", "/maps/.last_pose.json", "--start-mode", "localization"]
    arguments += ["--active-db-state", "/maps/.active_db", "--default-db", "/maps/rtabmap.db"]
    ros_arguments = ["--ros-args", "-p", "use_sim_time:=true"]
    assert pose_keeper.main(["supervise", *arguments, *ros_arguments]) == 0
    command = seen["command"]
    assert command[0] == sys.executable
    assert Path(command[1]) == KEEPER_PATH
    assert command[2:4] == ["run", "--boot"]
    assert len(command[4]) == 32 and int(command[4], 16) >= 0
    assert command[5:] == arguments + ros_arguments


def test_selftest_and_show_need_no_ros(tmp_path: Path, capsys: pytest.CaptureFixture) -> None:
    assert pose_keeper.main(["selftest"]) == 0
    assert pose_keeper.main(["show", "--state", str(tmp_path / "нет.json")]) == 0
    assert capsys.readouterr().out.strip() == "{}"
    path = tmp_path / ".last_pose.json"
    pose_keeper.save_state(str(path), recorded_state())
    assert pose_keeper.main(["show", "--state", str(path)]) == 0
    assert json.loads(capsys.readouterr().out)["pose_x"] == RECORDED.x


#: Настоящая обвязка на настоящих процессах. «Узел» пишет свой PID и живёт; по флагу — не слышит SIGTERM.
SUPERVISE_DRIVER = r"""
import importlib.util, sys
spec = importlib.util.spec_from_file_location("pose_keeper", sys.argv[1])
module = importlib.util.module_from_spec(spec)
sys.modules["pose_keeper"] = module
spec.loader.exec_module(module)
module.STOP_WAIT_S = 1.0
node = (
    "import os, signal, sys, time\n"
    "if sys.argv[2] == 'deaf': signal.signal(signal.SIGTERM, signal.SIG_IGN)\n"
    "open(sys.argv[1], 'w').write(str(os.getpid()))\n"
    "time.sleep(300)\n"
)
sys.exit(module.supervise([sys.executable, "-c", node, sys.argv[2], sys.argv[3]]))
"""


def process_is_gone(pid: int, timeout_s: float = 5.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            return True
        # Зомби до wait родителя ещё «жив» для kill -0: смотрим состояние процесса.
        try:
            if Path(f"/proc/{pid}/stat").read_text(encoding="utf-8").rsplit(")", 1)[1].split()[0] == "Z":
                return True
        except OSError:
            return True
        time.sleep(0.05)
    return False


@linux_only
@pytest.mark.parametrize("hearing", ["hears", "deaf"])
def test_sigterm_stops_the_supervisor_and_its_node(tmp_path: Path, hearing: str) -> None:
    pid_file = tmp_path / "node.pid"
    supervisor = subprocess.Popen(
        [sys.executable, "-c", SUPERVISE_DRIVER, str(KEEPER_PATH), str(pid_file), hearing],
        stderr=subprocess.PIPE,
        encoding="utf-8",
    )
    node_pid = None
    try:
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline and not (pid_file.exists() and pid_file.read_text().strip()):
            time.sleep(0.05)
        node_pid = int(pid_file.read_text())
        time.sleep(0.3)  # глухой «узел» должен успеть снять обработчик
        asked = time.monotonic()
        supervisor.send_signal(signal.SIGTERM)
        assert supervisor.wait(timeout=10) == 0
        took = time.monotonic() - asked
        assert process_is_gone(node_pid), "узел сторожа пережил обвязку"
        # Слышащий узел гасится сразу; глухого обвязка убивает через STOP_WAIT_S (здесь 1 с).
        assert took < (1.5 if hearing == "hears" else 3.5), f"остановка заняла {took:.1f} с"
        assert "новый запуск" not in supervisor.stderr.read()
    finally:
        if supervisor.poll() is None:
            supervisor.kill()
            supervisor.wait(timeout=10)
        if node_pid is not None:
            try:
                os.kill(node_pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


# ── Стартовый скрипт ─────────────────────────────────────────────────────────


def start_script_code() -> str:
    script = START_SCRIPT.read_text(encoding="utf-8")
    return "\n".join(line for line in script.splitlines() if not line.lstrip().startswith("#"))


def test_start_script_runs_the_keeper_beside_the_node() -> None:
    code = start_script_code()
    started = '/ros_scripts/ros_with_namespace.sh python3 /scripts/pose_keeper.py supervise "${POSE_KEEPER_ARGS[@]}" &'
    assert started in code
    # После launch и сторожа процессов: их $! не должен достаться сторожу позы.
    assert code.index("GUARD_PID=$!") < code.index(started) < code.index("POSE_KEEPER_PID=$!")
    # Сторож позы — не обязательный процесс: его падение не перезапускает rtabmap.
    assert 'python3 /ros_scripts/process_guard.py run "${REQUIRED_PROCESSES[@]}" &' in code
    assert not any("REQUIRED_PROCESSES" in line and "pose_keeper" in line for line in code.splitlines())
    assert 'wait -n "$LAUNCH_PID" "$GUARD_PID"' in code
    # Скрипт не запускается (старый чекаут, ошибка в файле) — rtabmap стартует без сторожа, с предупреждением.
    assert "if python3 /scripts/pose_keeper.py selftest >/dev/null 2>&1; then" in code
    assert "pose_keeper.py не запускается" in code


def test_keeper_node_gets_its_own_small_zenoh_session() -> None:
    # Пул приёма zenoh — на каждый линк (#4307): с пулом 16 МБ узел сторожа держал около 130 МБ ради одного
    # сообщения в секунду. С #5242 малый пул — общее умолчание, но сторож называет его явно.
    # Свой файл конфига — чтобы не переписать конфиг узлов rtabmap.
    code = start_script_code()
    session = "ZENOH_RX_BUFFER_SIZE=65535 ZENOH_SESSION_CONFIG_OUT=/tmp/zenoh_session_config_pose_keeper.json5"
    assert session in code
    wrapper = (ROOT / "docker/common/scripts/ros_with_namespace.sh").read_text(encoding="utf-8")
    assert 'GENERATED_CONFIG="${ZENOH_SESSION_CONFIG_OUT:-/tmp/zenoh_session_config.json5}"' in wrapper
    assert 'ZENOH_RX_BUFFER_SIZE="${ZENOH_RX_BUFFER_SIZE:-65535}"' in wrapper
    assert 'export ZENOH_SESSION_CONFIG_URI="$GENERATED_CONFIG"' in wrapper
    assert wrapper.rstrip().endswith('exec "$@"')  # $! в стартовом скрипте остаётся PID обвязки


def test_start_script_stops_the_keeper_with_the_node() -> None:
    code = start_script_code()
    stop = code[code.index("stop_launch() {") : code.index("trap ")]
    assert 'kill -TERM "$POSE_KEEPER_PID"' in stop
    assert stop.index('kill -TERM "$POSE_KEEPER_PID"') < stop.index('kill -INT "$LAUNCH_PID"')


def test_start_script_gives_the_keeper_the_database_mode_and_state_of_this_start() -> None:
    code = start_script_code()
    assert 'POSE_STATE="${RTABMAP_POSE_STATE:-/maps/.last_pose.json}"' in code
    assert (
        'POSE_KEEPER_ARGS=(--state "$POSE_STATE" --start-mode "$RTABMAP_START_MODE" '
        '--active-db-state "$ACTIVE_DB_STATE")'
    ) in code
    # База — та, что ушла в команду узла после подстановки базы прошлого запуска (#4346).
    assert code.index('LAUNCH_ARGS[index]="database_path:=$active_db"') < code.index("POSE_KEEPER_ARGS+=(--default-db")
    assert 'POSE_KEEPER_ARGS+=(--ros-args "${SIM_TIME_ROS_ARGS[@]}")' in code


def test_start_script_hands_the_trusted_pose_to_the_node_before_it_starts() -> None:
    code = start_script_code()
    asked = 'start_pose="$(python3 /scripts/pose_keeper.py start-pose "${POSE_KEEPER_ARGS[@]}")"'
    given = 'LAUNCH_ARGS+=("initial_pose:=$start_pose")'
    assert asked in code and given in code
    # Только в localization, только шесть чисел, и до того, как команда launch собрана.
    block = code[code.index('POSE_STATE="${RTABMAP_POSE_STATE') : code.index('echo "[start_rtabmap.sh] Launching with')]
    assert 'if [ "$RTABMAP_START_MODE" = "localization" ]; then' in block
    assert "start_pose_format='^-?[0-9]+\\.[0-9]+( -?[0-9]+\\.[0-9]+){5}$'" in block
    assert 'if [[ "$start_pose" =~ $start_pose_format ]]; then' in block
    assert block.index(asked) < block.index(given)
    assert code.index(given) < code.index("LAUNCH_COMMAND=(")
    # База у start-pose — та, что уйдёт узлу после подстановки базы прошлого запуска (#4346).
    assert code.index('LAUNCH_ARGS[index]="database_path:=$active_db"') < code.index(asked)


def test_start_script_carries_the_record_over_the_repair_of_the_database() -> None:
    code = start_script_code()
    stamp = 'stamp_before="$(python3 /scripts/pose_keeper.py stamp "$repair_db" 2>/dev/null)"'
    repair = 'python3 /scripts/repair_unclosed_db.py repair "$repair_db"'
    carry = 'python3 /scripts/pose_keeper.py restamp --state "$POSE_STATE" --db "$repair_db" --was "$stamp_before"'
    assert code.count(stamp) == 1 and code.count(repair) == 1 and code.count(carry) == 1
    # отпечаток — после решения о позе и прямо перед починкой, перенос — сразу после неё и до запуска узла
    assert code.index("pose_keeper.py start-pose") < code.index(stamp) < code.index(repair) < code.index(carry)
    assert code.index(carry) < code.index('"${LAUNCH_COMMAND[@]}"')
    assert code[code.index(stamp) + len(stamp) : code.index(repair)].strip() == ""
    # сбой переноса старту не мешает
    statement = code[code.index(carry) : code.index(";;", code.index(carry))]
    assert "|| echo" in statement and "exit" not in statement


def test_keeper_state_lives_on_the_writable_maps_volume() -> None:
    yaml = pytest.importorskip("yaml")
    compose = yaml.safe_load((ROOT / "docker/main/docker-compose.yaml").read_text(encoding="utf-8"))
    volumes = compose["services"]["rtabmap"]["volumes"]
    assert "./scripts/rtabmap:/scripts:ro" in volumes
    assert "./maps:/maps" in volumes
    assert pose_keeper.DEFAULT_STATE.startswith("/maps/")
    assert pose_keeper.DEFAULT_ACTIVE_DB_STATE == "/maps/.active_db"
