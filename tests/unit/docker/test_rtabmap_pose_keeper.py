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
* счисление по колёсам (#5379): поза колёс на время кадра узла (``WheelTrack``), где робот должен стоять по
  записи и колёсам (``reckoned_pose``), сценарии перезапуска узла на ходу, обвязка отсчётов (``WheelFeed``).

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


# ── Счисление по колёсам: перезапуск узла на ходу (#5379) ─────────────────────
#
# Узел на старте ставит робота в позу из базы на первом кадре и не знает, что робот проехал, пока узел не работал:
# стенд HIL 10.12.2026 — 24° ошибки курса за 1.4 с поворота, маршрут доехал 1 из 24. Сторож пишет рядом с позой позу
# колёсной одометрии (она живёт в другом контейнере и перезапуск rtabmap переживает) и на старте сдвигает запись на
# то, что колёса насчитали с тех пор. Отдаёт её узлу на время его следующего кадра: к нему узел позу и применит.


def near(pose: Pose, other: Pose, tolerance_m: float = 1e-6, tolerance_deg: float = 1e-6) -> bool:
    moved, turned = pose.distance_to(other)
    return moved <= tolerance_m and turned <= tolerance_deg


def step_pose(pose: Pose, forward: float, left: float = 0.0, turn_deg: float = 0.0) -> Pose:
    """Робот из ``pose`` проехал ``forward`` вперёд, ``left`` влево и повернул на ``turn_deg`` — в своих осях."""
    moved = pose_keeper.compose(pose, Pose(forward, left, turn_deg))
    return Pose(moved.x, moved.y, (moved.yaw_deg + 180.0) % 360.0 - 180.0)


def test_wheel_constants_fit_the_node_and_each_other() -> None:
    # Стоя отсчёты идут не реже, чем обновление узла отстаёт от кадра (робот, 14.12.2026: 0.25–0.47 с).
    assert pose_keeper.WHEEL_SAMPLE_MOVING_S < pose_keeper.WHEEL_SAMPLE_STILL_S <= 0.25
    # Кадр стоящего робота, пришедший раньше следующего отсчёта, должен найти ближайший.
    assert pose_keeper.WHEEL_NEAREST_S >= pose_keeper.WHEEL_SAMPLE_STILL_S - 0.1
    # Вперёд колёса продолжаются на кадр узла и возраст последнего отсчёта.
    assert pose_keeper.WHEEL_AHEAD_S >= pose_keeper.UPDATE_PERIOD_S + pose_keeper.WHEEL_SAMPLE_STILL_S
    assert pose_keeper.UPDATE_PERIOD_MIN_S < pose_keeper.UPDATE_PERIOD_S < pose_keeper.UPDATE_PERIOD_MAX_S
    # Перезапуск узла на роботе — 16 с до первого обновления (14.12.2026): запись за это время не стареет.
    assert pose_keeper.WHEEL_MAX_AGE_S >= 4 * 16.0


def test_pose_between_two_samples_goes_the_short_way_round() -> None:
    assert near(pose_keeper.between(Pose(0.0, 0.0, 0.0), Pose(0.02, 0.01, 2.0), 0.5), Pose(0.01, 0.005, 1.0))
    # Через ±180° — по короткой дуге в 2°, а не по длинной в 358°.
    assert near(pose_keeper.between(Pose(1.0, 1.0, 179.0), Pose(1.0, 1.0, -179.0), 0.5), Pose(1.0, 1.0, 180.0))
    assert near(pose_keeper.between(Pose(1.0, 1.0, 179.0), Pose(1.0, 1.0, -179.0), 0.25), Pose(1.0, 1.0, 179.5))


def test_advance_follows_the_arc_of_a_steady_speed() -> None:
    # Прямо: курс 90°, 0.3 м/с, 2 с — 0.6 м вдоль оси y карты.
    assert near(pose_keeper.advance(Pose(1.0, 2.0, 90.0), Pose(0.3, 0.0, 0.0), 2.0), Pose(1.0, 2.6, 90.0))
    # Разворот на месте, через ±180°.
    assert near(pose_keeper.advance(Pose(0.0, 0.0, 170.0), Pose(0.0, 0.0, 30.0), 1.0), Pose(0.0, 0.0, -160.0))
    # Четверть окружности: 0.5 м/с и 90°/с за секунду, радиус v/ω.
    radius = 0.5 / math.radians(90.0)
    assert near(pose_keeper.advance(Pose(0.0, 0.0, 0.0), Pose(0.5, 0.0, 90.0), 1.0), Pose(radius, radius, 90.0))
    # Боком (у дифференциального привода не бывает, но формула общая) и стоя.
    assert near(pose_keeper.advance(Pose(0.0, 0.0, 0.0), Pose(0.0, 0.2, 0.0), 1.0), Pose(0.0, 0.2, 0.0))
    assert pose_keeper.advance(Pose(3.0, 4.0, 5.0), pose_keeper.STILL, 9.0) == Pose(3.0, 4.0, 5.0)


@pytest.mark.parametrize("rate", [Pose(0.3, 0.0, 28.6), Pose(-0.2, 0.05, -40.0), Pose(0.4, 0.0, 1e-4)])
def test_advance_equals_many_small_steps(rate: Pose) -> None:
    whole = pose_keeper.advance(Pose(2.0, -1.0, 35.0), rate, 1.2)
    stepped = Pose(2.0, -1.0, 35.0)
    for _ in range(1200):
        stepped = step_pose(stepped, rate.x * 0.001, rate.y * 0.001, rate.yaw_deg * 0.001)
    assert near(whole, stepped, 1e-3, 1e-6)


def test_wheel_track_gives_the_wheels_at_the_time_of_the_node_frame() -> None:
    """Обновление узла приходит позже кадра: поза колёс берётся на время кадра, между двумя отсчётами."""
    track = pose_keeper.WheelTrack()
    track.add(100.0, Pose(2.0, 0.0, 10.0))
    track.add(100.1, Pose(2.02, 0.0, 13.0))
    track.add(100.2, Pose(2.04, 0.0, 16.0))
    assert near(track.at(100.05), Pose(2.01, 0.0, 11.5))
    assert near(track.at(100.1), Pose(2.02, 0.0, 13.0))
    assert near(track.at(100.175), Pose(2.035, 0.0, 15.25))
    assert track.latest() == (100.2, Pose(2.04, 0.0, 16.0))


def test_wheel_track_takes_the_nearest_sample_only_when_it_is_close() -> None:
    track = pose_keeper.WheelTrack()
    assert track.at(100.0) is None and track.latest() is None
    track.add(100.0, Pose(1.0, 0.0, 0.0))
    track.add(100.5, Pose(1.5, 0.0, 0.0))
    edge = pose_keeper.WHEEL_NEAREST_S
    assert track.at(None) is None
    assert track.at(100.0 - edge + 0.01) == Pose(1.0, 0.0, 0.0)  # чуть раньше первого отсчёта
    assert track.at(100.0 - edge - 0.01) is None  # кадр старше всего, что помним
    assert track.at(100.5 + edge - 0.01) == Pose(1.5, 0.0, 0.0)  # чуть позже последнего, робот стоит
    assert track.at(100.5 + edge + 0.01) is None  # колёса отстали: на это время их ещё нет
    # Назад ряд не продолжается и при длинном вылете: раньше первого отсчёта колёс не знаем.
    assert track.at(100.0 - edge - 0.01, pose_keeper.WHEEL_AHEAD_S) is None


def test_wheel_track_goes_on_ahead_of_the_last_sample_by_its_speed() -> None:
    """Поза нужна на следующий кадр узла, а он ещё не наступил: последний отсчёт продолжается своей скоростью."""
    track = pose_keeper.WheelTrack()
    track.add(99.9, Pose(0.97, 0.0, -2.0), Pose(0.3, 0.0, 20.0))
    track.add(100.0, Pose(1.0, 0.0, 0.0), Pose(0.3, 0.0, 20.0))
    rate = Pose(0.3, 0.0, 20.0)
    assert near(track.at(100.1), pose_keeper.advance(Pose(1.0, 0.0, 0.0), rate, 0.1))
    assert track.at(100.0 + pose_keeper.WHEEL_NEAREST_S + 0.01) is None  # для записи так далеко не заглядываем
    ahead = track.at(101.05, pose_keeper.WHEEL_AHEAD_S)
    assert near(ahead, pose_keeper.advance(Pose(1.0, 0.0, 0.0), rate, 1.05))
    assert ahead.yaw_deg == pytest.approx(21.0) and ahead.x > 1.29  # 21° и почти 0.31 м по дуге
    assert track.at(100.0 + pose_keeper.WHEEL_AHEAD_S + 0.01, pose_keeper.WHEEL_AHEAD_S) is None


def test_wheel_track_forgets_old_samples_and_starts_over_when_time_goes_back() -> None:
    track = pose_keeper.WheelTrack(keep_s=2.0)
    for index in range(50):
        track.add(100.0 + 0.1 * index, Pose(0.01 * index, 0.0, 0.0))
    assert track.samples[0][0] >= track.samples[-1][0] - 2.0 - 1e-9
    assert len(track.samples) <= 21
    track.add(track.samples[-1][0], Pose(9.0, 9.0, 9.0))  # тот же штамп второй раз — не отсчёт
    assert track.latest()[1] != Pose(9.0, 9.0, 9.0)
    # Часы пошли назад: издатель другой или сим начал время с нуля — старый ряд с новым не сшить.
    track.add(5.0, Pose(0.0, 0.0, 0.0))
    assert list(track.samples) == [(5.0, Pose(0.0, 0.0, 0.0), pose_keeper.STILL)]


def test_wheel_track_tells_driving_from_standing() -> None:
    track = pose_keeper.WheelTrack()
    assert not track.moving()
    track.add(1.0, Pose(0.0, 0.0, 0.0))
    assert not track.moving()
    track.add(2.0, Pose(0.0005, 0.0, 0.05))  # шум стоящего робота
    assert not track.moving()
    track.add(2.1, Pose(0.0155, 0.0, 0.05))  # 0.15 м/с
    assert track.moving()
    track.add(2.2, Pose(0.0155, 0.0, 3.0))  # разворот на месте
    assert track.moving()
    track.add(2.3, Pose(0.0155, 0.0, 3.0))
    assert not track.moving()


WHEEL_THEN = Pose(10.0, 5.0, 30.0)
WHEEL_SOURCE = "0110aa"
WRITTEN_UNIX = 1_797_200_000.0
#: Тот же файл базы после штатного закрытия узла: inode прежний, размер и время изменения другие.
STAMP_AFTER_CLOSE = "3367937:14073900:1796845299973699675"
STAMP_OTHER_FILE = "3367999:14073856:1796845211973699675"


def anchored_state(**changes) -> State:
    """Запись сторожа с колёсами: робот в RECORDED, колёсная одометрия в это время — WHEEL_THEN, сцепление доказано."""
    values = dict(
        wheel_x=WHEEL_THEN.x,
        wheel_y=WHEEL_THEN.y,
        wheel_yaw_deg=WHEEL_THEN.yaw_deg,
        wheel_source=WHEEL_SOURCE,
        written_unix=WRITTEN_UNIX,
        mode="localization",
        wheel_grip=True,
    )
    values.update(changes)
    return recorded_state(**values)


def reckon(state, wheel_now, age_s: float = 5.0, **changes):
    """``reckoned_pose`` с исправными остальными входами; ``changes`` портит один из них."""
    inputs = dict(start_mode="localization", database=DB, stamp_of_db=STAMP_AFTER_CLOSE, source_now=WHEEL_SOURCE)
    inputs.update(changes)
    return pose_keeper.reckoned_pose(
        state,
        inputs["start_mode"],
        inputs["database"],
        inputs["stamp_of_db"],
        wheel_now,
        inputs["source_now"],
        WRITTEN_UNIX + age_s,
    )


def test_same_file_compares_the_inode_only() -> None:
    assert pose_keeper.same_file(STAMP, STAMP)
    assert pose_keeper.same_file(STAMP, STAMP_AFTER_CLOSE)  # узел дописал базу при закрытии
    assert not pose_keeper.same_file(STAMP, STAMP_OTHER_FILE)  # файл подменили
    assert not pose_keeper.same_file(STAMP, None) and not pose_keeper.same_file(None, STAMP)
    assert not pose_keeper.same_file("", "")


def test_reckoned_pose_moves_the_record_by_what_the_wheels_counted() -> None:
    """Запись (4, −2, 90°); колёса с тех пор насчитали метр вперёд и 20° влево — робот в (4, −1, 110°)."""
    pose, how = reckon(anchored_state(), step_pose(WHEEL_THEN, 1.0, 0.0, 20.0), age_s=9.0)
    assert near(pose, Pose(4.0, -1.0, 110.0))
    assert "1.00 м" in how and "20.0°" in how and "за 9 с" in how
    # Колёса не сдвинулись — робот там же, где записан. Узел базу не дописал (отпечаток прежний) — то же самое.
    still, _ = reckon(anchored_state(), WHEEL_THEN, age_s=9.0)
    assert near(still, RECORDED)
    killed, _ = reckon(anchored_state(), WHEEL_THEN, age_s=9.0, stamp_of_db=STAMP)
    assert near(killed, RECORDED)


def test_reckoned_heading_stays_within_half_a_turn() -> None:
    pose, _ = reckon(anchored_state(pose_yaw_deg=170.0), step_pose(WHEEL_THEN, 0.0, 0.0, 25.0), age_s=3.0)
    assert pose.yaw_deg == pytest.approx(-165.0)


@pytest.mark.parametrize(
    "state,wheel_now,age_s,changes,why",
    [
        (None, WHEEL_THEN, 5.0, {}, "записи позы нет"),
        (recorded_state(), WHEEL_THEN, 5.0, {}, "в записи нет колёсной одометрии"),
        (anchored_state(wheel_source=None), WHEEL_THEN, 5.0, {}, "в записи нет колёсной"),
        (anchored_state(written_unix=None), WHEEL_THEN, 5.0, {}, "в записи нет колёсной"),
        # Съёмка: узел начинает новую карту, поза прошлого запуска ему не нужна.
        (anchored_state(), WHEEL_THEN, 5.0, {"start_mode": "mapping"}, "старт в режиме mapping"),
        # Запись сделана при съёмке: карту после неё достраивали и оптимизировали, поза в ней могла уехать.
        (anchored_state(mode="mapping"), WHEEL_THEN, 5.0, {}, "запись сделана в режиме mapping"),
        (anchored_state(mode=None), WHEEL_THEN, 5.0, {}, "запись сделана в режиме None"),
        (anchored_state(), WHEEL_THEN, 5.0, {"database": "/maps/sklad.db"}, "для другой базы"),
        # По тому же пути лежит другой файл: карту подменили.
        (anchored_state(), WHEEL_THEN, 5.0, {"stamp_of_db": STAMP_OTHER_FILE}, "подменён или не читается"),
        (anchored_state(), WHEEL_THEN, 5.0, {"stamp_of_db": None}, "подменён или не читается"),
        # Колёс на время кадра нет: одометрия молчит или отстала.
        (anchored_state(), None, 5.0, {}, "на время кадра узла нет"),
        (anchored_state(), WHEEL_THEN, 5.0, {"source_now": None}, "на время кадра узла нет"),
        # ros2-control перезапускали (выкатка, перезагрузка платы): одометрия началась с нуля.
        (anchored_state(), WHEEL_THEN, 5.0, {"source_now": "0220bb"}, "издатель колёсной одометрии сменился"),
        (anchored_state(), WHEEL_THEN, pose_keeper.WHEEL_MAX_AGE_S + 1.0, {}, "назад"),
        # Часы платы ушли назад (до синхронизации времени): возрасту записи верить нельзя.
        (anchored_state(), WHEEL_THEN, -3.0, {}, "назад"),
    ],
)
def test_reckoning_is_refused_when_the_wheels_cannot_be_trusted(state, wheel_now, age_s, changes, why) -> None:
    pose, reason = reckon(state, wheel_now, age_s, **changes)
    assert pose is None
    assert why in reason


def test_reckoning_is_refused_when_the_wheels_counted_more_than_the_robot_can_drive() -> None:
    """За 2 с робот проедет не больше 1.2 м/с × 2 с + 0.5 м запаса: 5 м — это другая одометрия."""
    limit = pose_keeper.WHEEL_MAX_SPEED_M_S * 2.0 + pose_keeper.WHEEL_SLACK_M
    far, reason = reckon(anchored_state(), step_pose(WHEEL_THEN, 5.0), age_s=2.0)
    assert far is None and "проехать не мог" in reason and "5.00 м" in reason
    assert reckon(anchored_state(), step_pose(WHEEL_THEN, limit - 0.01), age_s=2.0)[0] is not None
    assert reckon(anchored_state(), step_pose(WHEEL_THEN, limit + 0.01), age_s=2.0)[0] is None


def test_record_with_wheels_survives_the_file_and_old_records_still_load(tmp_path: Path) -> None:
    path = str(tmp_path / ".last_pose.json")
    assert pose_keeper.save_state(path, anchored_state())
    loaded = pose_keeper.load_state(path)
    assert loaded.wheel == WHEEL_THEN and loaded.wheel_source == WHEEL_SOURCE and loaded.written_unix == WRITTEN_UNIX
    assert loaded.pose == RECORDED and loaded.mode == "localization"
    # Запись, сделанная сторожем до счисления: колёс и режима в ней нет, поза читается как раньше.
    old = recorded_state()
    assert pose_keeper.save_state(path, old) and pose_keeper.save_state(path, old)
    loaded = pose_keeper.load_state(path)
    assert loaded.pose == RECORDED and loaded.wheel is None and loaded.wheel_source is None and loaded.mode is None


@pytest.mark.parametrize(
    "field,value",
    [
        ("wheel_x", float("nan")),
        ("wheel_yaw_deg", "30"),
        ("wheel_y", True),
        ("written_unix", float("inf")),
        ("wheel_source", 17),
        ("mode", 1),
    ],
)
def test_record_with_a_broken_wheel_field_is_not_trusted(field, value) -> None:
    record = dict(pose_keeper.asdict(anchored_state()), seq=3)
    record[field] = value
    body = json.dumps(record, ensure_ascii=False, sort_keys=True).encode("utf-8")
    assert pose_keeper.decode_slot(b"%08x " % zlib.crc32(body) + body) is None


class Wheels:
    """Колёсная одометрия «робота»: поза в своём кадре, скорость и отпечаток издателя.

    Сторожу отдаёт позу на время кадра; на время впереди — продолжает нынешней скоростью, как ``WheelTrack``.
    """

    def __init__(self, pose: Pose = WHEEL_THEN, source: str | None = WHEEL_SOURCE) -> None:
        self.pose = pose
        self.rate = pose_keeper.STILL
        self.source = source
        self.now = 500.0
        self.asked: list = []
        self.silent = False

    def reading(self, stamp, reach_s=pose_keeper.WHEEL_NEAREST_S):
        self.asked.append((stamp, reach_s))
        if self.silent or stamp is None:
            return None, self.source
        ahead = stamp - self.now
        if ahead <= 0.0:
            return self.pose, self.source
        if ahead > reach_s:
            return None, self.source
        return pose_keeper.advance(self.pose, self.rate, ahead), self.source


class Trip:
    """Робот с колёсами и часами: поза на карте и поза колёс меняются одними и теми же шагами.

    ``node`` — что сообщает «узел rtabmap»: отданную ему позу он применяет к своему следующему кадру, а между
    кадрами ведёт свою позу одометрией (:meth:`node_update`). ``lidar`` — лидарная одометрия в своём кадре: видит,
    что робот прошёл на самом деле; сторожу приходит после каждого обновления узла, как в узле ``run``.
    """

    def __init__(self, robot: Robot, start: Pose = HOME) -> None:
        self.robot = robot
        self.wheels = Wheels()
        self.lidar = Pose(3.0, -1.0, 45.0)
        self.lidar_silent = False
        self.truth = start
        self.unix = WRITTEN_UNIX
        self.ref = 0
        self.node = start
        self.node_truth = start
        self.applied = 0

    @property
    def stamp(self) -> float:
        return self.wheels.now

    def boot(self, start_mode: str = "localization", wheels: bool = True):
        self.robot.boots += 1
        return pose_keeper.Keeper(
            str(self.robot.state),
            f"boot-{self.robot.boots}",
            start_mode,
            str(self.robot.directory / ".active_db"),
            str(self.robot.database),
            self.robot.received.append,
            wheel=self.wheels.reading if wheels else None,
            clock=lambda: self.unix,
        )

    def move(self, forward: float, left: float = 0.0, turn_deg: float = 0.0, seconds: float = 1.0) -> None:
        """Робот проехал шаг: сдвинулись и он на карте, и колёса; прошло ``seconds``."""
        self.truth = step_pose(self.truth, forward, left, turn_deg)
        self.lidar = step_pose(self.lidar, forward, left, turn_deg)
        self.wheels.pose = step_pose(self.wheels.pose, forward, left, turn_deg)
        self.unix += seconds
        self.wheels.now += seconds

    def spin(self, forward: float, turn_deg: float = 0.0, seconds: float = 1.0) -> None:
        """Колёса провернулись, а робот остался на месте (подставки, упор): лидарная одометрия и поза те же."""
        self.wheels.pose = step_pose(self.wheels.pose, forward, 0.0, turn_deg)
        self.unix += seconds
        self.wheels.now += seconds

    def cruise(self, forward_m_s: float = 0.0, turn_deg_s: float = 0.0) -> None:
        """Скорость, с которой робот едет сейчас: её видят колёса."""
        self.wheels.rate = Pose(forward_m_s, 0.0, turn_deg_s)

    def drive(self, seconds: float) -> None:
        """Робот едет ``seconds`` с нынешней скоростью."""
        self.truth = pose_keeper.advance(self.truth, self.wheels.rate, seconds)
        self.lidar = pose_keeper.advance(self.lidar, self.wheels.rate, seconds)
        self.wheels.pose = pose_keeper.advance(self.wheels.pose, self.wheels.rate, seconds)
        self.unix += seconds
        self.wheels.now += seconds

    def update(self, keeper, pose: Pose | None = None) -> None:
        """Обновление узла: он сообщает ``pose`` (по умолчанию — где робот на самом деле)."""
        self.ref += 1
        keeper.on_update(self.truth if pose is None else pose, self.ref, self.stamp)
        if not self.lidar_silent:
            keeper.on_lidar_odometry(self.stamp, self.lidar)

    def asked_last(self, reach_s: float):
        """Последний запрос колёс с таким запасом вперёд: запись и возврат позы спрашивают их по-разному."""
        return [ask for ask in self.wheels.asked if ask[1] == reach_s][-1]

    def rise(self, pose: Pose) -> None:
        """Узел поднялся и считает, что робот в ``pose``."""
        self.node = pose
        self.node_truth = self.truth
        self.applied = len(self.robot.received)

    def node_update(self, keeper) -> None:
        """Кадр узла: отданную с прошлого кадра позу он применяет к этому, иначе ведёт свою одометрией."""
        if len(self.robot.received) > self.applied:
            self.applied = len(self.robot.received)
            self.node = self.robot.received[-1]
        else:
            driven = pose_keeper.compose(pose_keeper.inverse(self.node_truth), self.truth)
            self.node = step_pose(self.node, driven.x, driven.y, driven.yaw_deg)
        self.node_truth = self.truth
        self.update(keeper, pose=self.node)


@pytest.fixture
def trip(robot: Robot) -> Trip:
    return Trip(robot)


def drive_and_record(trip: Trip, keeper, steps: int = 12) -> None:
    trip.update(keeper)
    for _ in range(steps):
        trip.move(0.15, 0.0, 3.0)
        trip.update(keeper)


def restart_gracefully(trip: Trip, blind_s: float = 7.0, forward_m_s: float = 0.15, turn_deg_s: float = 6.0):
    """Узел записал маршрут, штатно закрылся и поднялся в позе закрытия; ``blind_s`` робот ехал без него.

    Возвращает (сторож нового запуска, поза закрытия узла).
    """
    drive_and_record(trip, trip.boot())
    closed_at = trip.truth
    trip.robot.close_gracefully()  # узел дописал в базу позу закрытия
    trip.cruise(forward_m_s, turn_deg_s)
    trip.drive(blind_s)
    trip.rise(closed_at)
    return trip.boot(), closed_at


def test_record_carries_the_wheels_of_the_same_frame_and_the_mode(trip: Trip) -> None:
    keeper = trip.boot()
    drive_and_record(trip, keeper)
    state = trip.robot.recorded()
    assert near(state.pose, trip.truth) and near(state.wheel, trip.wheels.pose)
    assert state.wheel_source == WHEEL_SOURCE and state.written_unix == pytest.approx(trip.unix)
    assert state.mode == "localization"
    # Колёса спрошены на время кадра, а не «сейчас», и без продолжения вперёд.
    assert trip.asked_last(pose_keeper.WHEEL_NEAREST_S) == (trip.stamp, pose_keeper.WHEEL_NEAREST_S)


def test_record_without_a_wheel_reading_carries_no_anchor(trip: Trip) -> None:
    keeper = trip.boot()
    trip.wheels.silent = True
    drive_and_record(trip, keeper)
    state = trip.robot.recorded()
    assert near(state.pose, trip.truth)
    assert state.wheel is None and state.wheel_source is None
    # Колёса замолчали у сторожа, который сцеплению уже верит: запись без колёс о сцеплении не говорит ничего.
    trip.wheels.silent = False
    drive_and_record(trip, keeper)
    assert trip.robot.recorded().wheel_grip is True
    trip.wheels.silent = True
    trip.move(0.15, 0.0, 3.0)
    trip.update(keeper)
    state = trip.robot.recorded()
    assert near(state.pose, trip.truth) and state.wheel is None and state.wheel_grip is None


def test_restart_during_a_steady_turn_lands_on_the_next_frame_of_the_node(
    trip: Trip, capsys: pytest.CaptureFixture
) -> None:
    """Главный случай #5379: узел перезапустили, а робот едет и поворачивает — и до, и после его старта.

    Узел применит отданную позу к следующему кадру, через период обновлений. Отдай сторож позу на время своего
    кадра — робот успел бы уйти от неё на 0.3 м и 30°, и узел остался бы потерянным.
    """
    second, closed_at = restart_gracefully(trip, forward_m_s=0.3, turn_deg_s=30.0)
    assert closed_at.distance_to(trip.truth)[1] > 40.0  # без счисления ошибка курса больше 40°
    at_decision = trip.truth
    trip.node_update(second)  # узел поднялся в позе из базы
    assert len(trip.robot.received) == 1
    log = capsys.readouterr().err
    assert "по колёсам робот в" in log and "Отдаю поправленную" in log
    assert trip.robot.recorded().boot == "boot-1"  # пока узел позу не подтвердил, прошлая запись цела
    given = trip.robot.received[0]
    assert not pose_keeper.close_enough(given, at_decision)  # отдана не поза «сейчас»
    trip.drive(pose_keeper.UPDATE_PERIOD_S)
    assert near(given, trip.truth, 1e-6, 1e-6)  # а поза на время следующего кадра узла
    trip.node_update(second)  # узел применил её к этому кадру
    assert len(trip.robot.received) == 1
    log = capsys.readouterr().err
    assert "поза восстановлена" in log and "обновлений: 1" in log
    state = trip.robot.recorded()
    assert state.boot == "boot-2" and state.wheel is not None and near(state.pose, trip.truth)


def test_restart_of_a_robot_that_stopped_meanwhile_gives_the_pose_of_now(
    trip: Trip, capsys: pytest.CaptureFixture
) -> None:
    """Робот ехал вслепую и встал до первого кадра узла: поза на следующий кадр — та же, что сейчас."""
    second, closed_at = restart_gracefully(trip)
    assert closed_at.distance_to(trip.truth)[1] > 40.0
    trip.cruise()  # стоит
    trip.node_update(second)
    assert len(trip.robot.received) == 1 and near(trip.robot.received[0], trip.truth)
    trip.drive(pose_keeper.UPDATE_PERIOD_S)
    trip.node_update(second)
    assert len(trip.robot.received) == 1
    assert "поза восстановлена" in capsys.readouterr().err


def test_braking_robot_overshoots_once_and_is_corrected_on_the_next_frame(
    trip: Trip, capsys: pytest.CaptureFixture
) -> None:
    """Колёса продолжены прежней скоростью, а робот затормозил: остаток виден на следующем кадре и отдаётся снова."""
    second, _ = restart_gracefully(trip, forward_m_s=0.3, turn_deg_s=30.0)
    trip.node_update(second)
    trip.cruise()  # сразу после решения сторожа робот встал
    trip.drive(pose_keeper.UPDATE_PERIOD_S)
    overshoot = trip.robot.received[0].distance_to(trip.truth)
    assert overshoot[0] > 0.25 and overshoot[1] > 25.0
    trip.node_update(second)  # узел встал в позу с перелётом
    assert len(trip.robot.received) == 2 and near(trip.robot.received[1], trip.truth)
    assert "отдаю снова" in capsys.readouterr().err
    trip.drive(pose_keeper.UPDATE_PERIOD_S)
    trip.node_update(second)
    assert len(trip.robot.received) == 2
    log = capsys.readouterr().err
    assert "поза восстановлена" in log and "обновлений: 2" in log


def test_pose_is_given_for_the_measured_period_of_the_node(trip: Trip) -> None:
    """Сколько от кадра до кадра, сторож меряет сам: узел, занятый дольше секунды, применит позу позже."""
    second, _ = restart_gracefully(trip, forward_m_s=0.3, turn_deg_s=30.0)
    trip.node_update(second)
    assert trip.asked_last(pose_keeper.WHEEL_AHEAD_S) == (
        trip.stamp + pose_keeper.UPDATE_PERIOD_S,
        pose_keeper.WHEEL_AHEAD_S,
    )
    trip.cruise(0.0, 12.0)  # робот сменил скорость: первая поза придётся мимо
    trip.drive(1.3)
    trip.node_update(second)
    assert second.update_period_s == pytest.approx(1.3)
    assert trip.asked_last(pose_keeper.WHEEL_AHEAD_S) == (pytest.approx(trip.stamp + 1.3), pose_keeper.WHEEL_AHEAD_S)
    trip.drive(1.3)
    assert near(trip.robot.received[-1], trip.truth)
    # Промежуток вне разумного (узел молчал десять секунд) намеренный период не портит.
    trip.drive(10.0)
    trip.node_update(second)
    assert second.update_period_s == pytest.approx(1.3)


def test_node_crash_while_driving_is_reckoned_too_not_thrown_back_to_the_record(
    trip: Trip, capsys: pytest.CaptureFixture
) -> None:
    """Узел упал, базу не дописал. Запись сторожа отстаёт от робота: без колёс он вернулся бы в неё."""
    first = trip.boot()
    drive_and_record(trip, first)
    recorded = trip.robot.recorded().pose
    for _ in range(4):
        trip.move(0.15, 0.0, 0.0)
    assert recorded.distance_to(trip.truth)[0] == pytest.approx(0.6)
    second = trip.boot()
    trip.update(second, pose=HOME)  # в базе — поза последней штатной остановки
    assert len(trip.robot.received) == 1 and near(trip.robot.received[0], trip.truth)
    assert not near(trip.robot.received[0], recorded, 0.3, 5.0)
    assert "по колёсам" in capsys.readouterr().err


def test_restart_of_a_standing_robot_publishes_nothing(trip: Trip, capsys: pytest.CaptureFixture) -> None:
    first = trip.boot()
    drive_and_record(trip, first)
    trip.robot.close_gracefully()
    trip.unix += 20.0
    second = trip.boot()
    trip.update(second, pose=Pose(trip.truth.x + 0.02, trip.truth.y, trip.truth.yaw_deg - 0.5))
    assert trip.robot.received == []
    assert "сходится со счислением по колёсам" in capsys.readouterr().err
    assert trip.robot.recorded().boot == "boot-2"


def test_new_odometry_publisher_leaves_the_old_rule_in_charge(trip: Trip, capsys: pytest.CaptureFixture) -> None:
    """Выкатка перезапустила и ros2-control: одометрия с нуля. Штатная остановка — поза узла остаётся."""
    first = trip.boot()
    drive_and_record(trip, first)
    closed_at = trip.truth
    trip.robot.close_gracefully()
    trip.wheels.pose, trip.wheels.source = Pose(0.0, 0.0, 0.0), "0220bb"
    second = trip.boot()
    trip.update(second, pose=closed_at)
    assert trip.robot.received == []
    log = capsys.readouterr().err
    assert "остаётся" in log and "издатель колёсной одометрии сменился" in log
    # И сцепление с новой одометрией надо доказывать заново: «верю» из записи к ней не относится.
    state = trip.robot.recorded()
    assert state.boot == "boot-2" and state.wheel_source == "0220bb" and state.wheel_grip is None


def test_power_cut_with_new_odometry_still_gives_the_record_back(trip: Trip, capsys: pytest.CaptureFixture) -> None:
    """Обрыв питания: одометрия после включения другая, счисления нет — работает прежний возврат записи."""
    first = trip.boot()
    drive_and_record(trip, first)
    recorded = trip.robot.recorded().pose
    trip.wheels.pose, trip.wheels.source = Pose(0.0, 0.0, 0.0), "0330cc"
    trip.unix += 3600.0
    second = trip.boot()
    trip.update(second, pose=HOME)
    assert trip.robot.received == [recorded]
    assert "Отдаю записанную" in capsys.readouterr().err


def test_stale_record_is_not_reckoned(trip: Trip, capsys: pytest.CaptureFixture) -> None:
    first = trip.boot()
    drive_and_record(trip, first)
    closed_at = trip.truth
    trip.robot.close_gracefully()
    trip.move(0.5, 0.0, 10.0, seconds=pose_keeper.WHEEL_MAX_AGE_S + 5.0)
    second = trip.boot()
    trip.update(second, pose=closed_at)
    assert trip.robot.received == []
    assert "счислению верю не дольше" in capsys.readouterr().err


def test_record_made_while_mapping_is_not_reckoned_into_localization(trip: Trip, capsys: pytest.CaptureFixture) -> None:
    """Съёмку закончили, узел поднят в localization: карту при закрытии достраивали — позе из съёмки не верим."""
    first = trip.boot(start_mode="mapping")
    drive_and_record(trip, first)
    assert trip.robot.recorded().mode == "mapping"
    closed_at = trip.truth
    trip.robot.close_gracefully()
    trip.move(0.4, 0.0, 30.0, seconds=6.0)
    second = trip.boot()
    trip.update(second, pose=closed_at)
    assert trip.robot.received == []
    log = capsys.readouterr().err
    assert "остаётся" in log and "запись сделана в режиме mapping" in log


def test_replaced_database_is_not_reckoned(trip: Trip, capsys: pytest.CaptureFixture) -> None:
    """По пути базы лежит другой файл (карту залили заново): поза из прежней карты в новой ничего не значит."""
    first = trip.boot()
    drive_and_record(trip, first)
    fresh = trip.robot.database.with_name("fresh.db")
    fresh.write_bytes(b"another map")
    os.replace(fresh, trip.robot.database)
    trip.move(0.4, 0.0, 30.0, seconds=6.0)
    second = trip.boot()
    trip.update(second, pose=HOME)
    assert trip.robot.received == []
    log = capsys.readouterr().err
    assert "остаётся" in log and "подменён или не читается" in log


def test_keeper_without_wheels_writes_and_decides_as_before(trip: Trip, capsys: pytest.CaptureFixture) -> None:
    first = trip.boot(wheels=False)
    drive_and_record(trip, first)
    state = trip.robot.recorded()
    assert state.wheel is None and state.wheel_source is None and trip.wheels.asked == []
    closed_at = trip.truth
    trip.robot.close_gracefully()
    for _ in range(5):
        trip.move(0.15, 0.0, 6.0)
    # Следующий запуск уже с колёсами, но запись без них: решает прежнее правило, и в журнале нет слов про колёса.
    second = trip.boot()
    trip.update(second, pose=closed_at)
    assert trip.robot.received == []
    log = capsys.readouterr().err
    assert "остаётся" in log and "колёс" not in log


def test_node_that_never_takes_the_pose_is_given_it_every_frame_and_then_given_up(
    trip: Trip, capsys: pytest.CaptureFixture
) -> None:
    second, closed_at = restart_gracefully(trip)
    trip.cruise()
    for _ in range(pose_keeper.RESTORE_CONFIRM_UPDATES + 1):
        trip.update(second, pose=closed_at)  # узел позу не принимает
        trip.drive(pose_keeper.UPDATE_PERIOD_S)
    # Решение и каждое следующее обновление, кроме последнего, на котором сторож сдаётся.
    assert len(trip.robot.received) == pose_keeper.RESTORE_CONFIRM_UPDATES
    assert all(near(pose, trip.truth) for pose in trip.robot.received)
    log = capsys.readouterr().err
    assert "ОШИБКА: узел не встал в позу по колёсам" in log
    assert trip.robot.recorded().boot == "boot-2"  # дальше пишется то, что сообщает узел
    trip.update(second, pose=closed_at)
    assert len(trip.robot.received) == pose_keeper.RESTORE_CONFIRM_UPDATES


def test_wheels_gone_during_the_restore_end_it(trip: Trip, capsys: pytest.CaptureFixture) -> None:
    """Одометрия замолчала посреди возврата: проверить позу узла нечем — сторож её больше не отдаёт."""
    second, closed_at = restart_gracefully(trip)
    trip.cruise()
    trip.update(second, pose=closed_at)
    assert len(trip.robot.received) == 1
    capsys.readouterr()
    trip.wheels.silent = True
    trip.drive(pose_keeper.UPDATE_PERIOD_S)
    trip.update(second, pose=closed_at)
    assert len(trip.robot.received) == 1
    assert "счисление по колёсам пропало" in capsys.readouterr().err
    assert trip.robot.recorded().boot == "boot-2"
    trip.update(second, pose=closed_at)
    assert len(trip.robot.received) == 1


def test_after_the_pose_is_restored_the_wheels_no_longer_steer_the_node(
    trip: Trip, capsys: pytest.CaptureFixture
) -> None:
    """Счисление — дело старта. Дальше узел поправляет себя по карте сам: расхождение с колёсами после этого —
    пробуксовка и поправки локализации, а не повод отдавать ему позу."""
    second, _ = restart_gracefully(trip)
    trip.cruise()
    trip.node_update(second)
    trip.drive(pose_keeper.UPDATE_PERIOD_S)
    trip.node_update(second)
    assert len(trip.robot.received) == 1 and "поза восстановлена" in capsys.readouterr().err
    assert second.reckoning is None and second.restoring is None
    corrected = step_pose(trip.truth, 0.5, 0.0, 12.0)  # узел нашёл себя в полуметре от того, что говорят колёса
    for _ in range(3):
        trip.drive(pose_keeper.UPDATE_PERIOD_S)
        trip.update(second, pose=corrected)
    assert len(trip.robot.received) == 1
    assert near(trip.robot.recorded().pose, corrected)
    assert "по колёсам" not in capsys.readouterr().err


def test_pose_of_now_is_given_when_the_wheels_cannot_be_carried_ahead(trip: Trip) -> None:
    """На время следующего кадра колёс нет (кадр без времени): отдаётся поза на этот кадр — стоящему она та же."""
    drive_and_record(trip, trip.boot())
    closed_at = trip.truth
    trip.robot.close_gracefully()
    trip.move(0.6, 0.0, 30.0, seconds=5.0)
    second = trip.boot()
    real_reading = trip.wheels.reading

    def only_now(stamp, reach_s=pose_keeper.WHEEL_NEAREST_S):
        if reach_s > pose_keeper.WHEEL_NEAREST_S:
            return None, trip.wheels.source
        return real_reading(stamp, reach_s)

    second.wheel = only_now
    trip.update(second, pose=closed_at)
    assert len(trip.robot.received) == 1 and near(trip.robot.received[0], trip.truth)


class Gate:
    def __init__(self) -> None:
        self.opened = 0

    def open(self) -> None:
        self.opened += 1


def odometry_message(
    stamp: float, x: float, y: float, yaw_deg: float, forward_m_s: float = 0.0, turn_rad_s: float = 0.0
):
    """``nav_msgs/Odometry`` без ROS: штамп, поза и скорость в осях робота."""
    from types import SimpleNamespace

    whole = int(stamp)
    half = math.radians(yaw_deg) / 2.0
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=whole, nanosec=int(round((stamp - whole) * 1e9)))),
        pose=SimpleNamespace(
            pose=SimpleNamespace(
                position=SimpleNamespace(x=x, y=y, z=0.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=math.sin(half), w=math.cos(half)),
            )
        ),
        twist=SimpleNamespace(
            twist=SimpleNamespace(
                linear=SimpleNamespace(x=forward_m_s, y=0.0, z=0.0),
                angular=SimpleNamespace(x=0.0, y=0.0, z=turn_rad_s),
            )
        ),
    )


def test_odometry_message_gives_stamp_metres_degrees_and_speed() -> None:
    stamp, pose, rate = pose_keeper.odometry_pose(odometry_message(1797200123.25, 1.5, -0.25, -135.0, 0.3, 0.5))
    assert stamp == pytest.approx(1797200123.25)
    assert near(pose, Pose(1.5, -0.25, -135.0), 1e-9, 1e-9)
    assert rate.x == pytest.approx(0.3) and rate.y == 0.0 and rate.yaw_deg == pytest.approx(math.degrees(0.5))
    # Скорость не число (драйвер ещё не дал отсчёта) — ряд вперёд не продолжаем: робот «стоит».
    _, _, broken = pose_keeper.odometry_pose(odometry_message(10.0, 0.0, 0.0, 0.0, float("nan"), 0.5))
    assert broken == pose_keeper.STILL


def test_feed_samples_often_only_while_the_robot_drives() -> None:
    """Стоя — четыре отсчёта в секунду, на ходу — десять: поток 50 Гц узел не будит ни в том, ни в другом случае."""
    still, moving = pose_keeper.WHEEL_SAMPLE_STILL_S, pose_keeper.WHEEL_SAMPLE_MOVING_S
    gate, now = Gate(), [0.0]
    feed = pose_keeper.WheelFeed(gate, lambda: [WHEEL_SOURCE], clock=lambda: now[0])
    feed.tick()
    assert gate.opened == 1  # первый отсчёт — сразу
    feed.on_odometry(odometry_message(10.0, 0.0, 0.0, 0.0))
    for moment in (0.1, 0.2, still - 0.01):
        now[0] = moment
        feed.tick()
    assert gate.opened == 1 and feed.period_s() == still
    now[0] = still
    feed.tick()
    assert gate.opened == 2
    feed.on_odometry(odometry_message(10.25, 0.04, 0.0, 0.0))  # поехал
    assert feed.period_s() == moving
    for index in range(1, 6):
        now[0] += moving + 0.001  # чуть больше периода: шаг ожидания узла не точнее
        feed.tick()
        feed.on_odometry(odometry_message(10.25 + 0.1 * index, 0.04 + 0.015 * index, 0.0, 0.0))
    assert gate.opened == 7
    now[0] += moving / 2.0
    feed.tick()
    assert gate.opened == 7  # раньше периода ворота не открываются и на ходу
    feed.on_odometry(odometry_message(10.85, 0.115, 0.0, 0.0))  # встал
    now[0] += moving
    feed.tick()
    assert gate.opened == 7 and feed.period_s() == still


def test_feed_reads_the_wheels_at_the_frame_time_and_names_their_publisher() -> None:
    publishers, now = [["0110aa"]], [0.0]
    feed = pose_keeper.WheelFeed(Gate(), lambda: publishers[0], clock=lambda: now[0])
    feed.on_odometry(odometry_message(20.0, 1.0, 0.0, 0.0))
    feed.on_odometry(odometry_message(20.2, 1.04, 0.0, 4.0))
    pose, source = feed.reading(20.1)
    assert near(pose, Pose(1.02, 0.0, 2.0)) and source == "0110aa"
    # ros2-control перезапустили: издатель другой. Узел узнаёт об этом не позже чем через секунду.
    publishers[0] = ["0220bb"]
    assert feed.reading(20.1)[1] == "0110aa"
    now[0] = pose_keeper.WHEEL_SOURCE_REFRESH_S
    assert feed.reading(20.1)[1] == "0220bb"
    publishers[0] = ["0330cc", "0220bb"]  # два издателя — отпечаток от порядка в графе не зависит
    now[0] = 2 * pose_keeper.WHEEL_SOURCE_REFRESH_S
    assert feed.reading(20.1)[1] == "0220bb,0330cc"
    publishers[0] = []
    now[0] = 3 * pose_keeper.WHEEL_SOURCE_REFRESH_S
    assert feed.reading(20.1) == (pose, None)


def test_feed_carries_the_wheels_ahead_by_the_speed_of_the_last_message() -> None:
    """Поза на следующий кадр узла: последнее сообщение одометрии продолжается своей скоростью."""
    feed = pose_keeper.WheelFeed(Gate(), lambda: ["0110aa"], clock=lambda: 0.0)
    feed.on_odometry(odometry_message(30.0, 2.0, 1.0, 90.0, forward_m_s=0.2, turn_rad_s=0.0))
    assert feed.reading(31.0)[0] is None  # для записи так далеко вперёд не заглядываем
    ahead, source = feed.reading(31.0, pose_keeper.WHEEL_AHEAD_S)
    assert near(ahead, Pose(2.0, 1.2, 90.0)) and source == "0110aa"
    turning = pose_keeper.WheelFeed(Gate(), lambda: ["0110aa"], clock=lambda: 0.0)
    turning.on_odometry(odometry_message(30.0, 0.0, 0.0, 0.0, forward_m_s=0.0, turn_rad_s=0.5))
    spun, _ = turning.reading(31.05, pose_keeper.WHEEL_AHEAD_S)
    assert spun.yaw_deg == pytest.approx(math.degrees(0.5) * 1.05)  # 30° за кадр узла при 0.5 рад/с


def test_gate_lets_one_message_through_per_opening() -> None:
    class Base:
        def __init__(self) -> None:
            self.base_ready = True

    gate = pose_keeper.gated_callback_group(Base)
    assert gate.base_ready and not gate.can_execute(object())
    assert gate.beginning_execution(object()) is False
    gate.open()
    gate.open()  # второй вызов до прихода сообщения ничего не добавляет
    assert gate.can_execute(object())
    assert gate.beginning_execution(object()) is True
    assert not gate.can_execute(object()) and gate.beginning_execution(object()) is False
    assert gate.ending_execution(object()) is None


def test_start_script_gives_the_keeper_the_wheel_topic_after_start_pose() -> None:
    code = START_SCRIPT.read_text(encoding="utf-8")
    start_pose_call = code.index("pose_keeper.py start-pose")
    wheel_key = code.index("--wheel-odom-topic")
    supervise_call = code.index("pose_keeper.py supervise")
    assert start_pose_call < wheel_key < supervise_call  # start-pose этого ключа не знает
    assert 'off) POSE_KEEPER_ARGS+=(--wheel-odom-topic "")' in code
    assert "${RTABMAP_WHEEL_ODOM_TOPIC:-/diff_drive_controller/odom}" in code


def test_wheel_topic_reaches_the_container_and_the_node_parser() -> None:
    compose = (ROOT / "docker" / "main" / "docker-compose.yaml").read_text(encoding="utf-8")
    assert "- RTABMAP_WHEEL_ODOM_TOPIC=${RTABMAP_WHEEL_ODOM_TOPIC:-/diff_drive_controller/odom}" in compose
    source = KEEPER_PATH.read_text(encoding="utf-8")
    assert '"--wheel-odom-topic"' in source
    assert pose_keeper.DEFAULT_WHEEL_ODOM_TOPIC == "/diff_drive_controller/odom"


# ── Сцепление колёс (#5379): колёсная одометрия против лидарной, пока узел жив ──────

GRIP_SOURCE = "0110aa"


class GripRun:
    """Два ряда одометрии одного робота: колёсная и лидарная, каждая в своём кадре, отсчёт раз в секунду."""

    def __init__(self, guard=None, wheel: Pose = Pose(10.0, 5.0, 30.0), lidar: Pose = Pose(-2.0, 1.0, -75.0)) -> None:
        self.guard = guard if guard is not None else pose_keeper.GripGuard()
        self.wheel = wheel
        self.lidar = lidar
        self.stamp = 100.0
        self.source = GRIP_SOURCE
        self.said: list = []

    def tick(self, seconds: float = 1.0, wheel: bool = True):
        self.stamp += seconds
        said = self.guard.on_sample(self.stamp, self.wheel if wheel else None, self.lidar, self.source)
        if said:
            self.said.append(said)
        return said

    def both(self, forward: float, left: float = 0.0, turn_deg: float = 0.0, seconds: float = 1.0):
        """Робот проехал шаг: его видят и колёса, и лидар."""
        self.wheel = step_pose(self.wheel, forward, left, turn_deg)
        self.lidar = step_pose(self.lidar, forward, left, turn_deg)
        return self.tick(seconds)

    def wheels_only(self, forward: float, turn_deg: float = 0.0, seconds: float = 1.0):
        """Колёса провернулись, робот остался на месте: подставки, упор в стену."""
        self.wheel = step_pose(self.wheel, forward, 0.0, turn_deg)
        return self.tick(seconds)

    def lidar_only(self, forward: float, left: float = 0.0, turn_deg: float = 0.0, seconds: float = 1.0):
        """Робот сдвинулся, колёса не крутились: его несут."""
        self.lidar = step_pose(self.lidar, forward, left, turn_deg)
        return self.tick(seconds)


def test_grip_thresholds_are_in_order() -> None:
    # Допуск расхождения - не строже порога, с которого сторож вообще вмешивается в позу.
    assert pose_keeper.GRIP_SLACK_M >= pose_keeper.RESTORE_MOVE_M
    assert pose_keeper.GRIP_SLACK_DEG >= pose_keeper.RESTORE_TURN_DEG
    # Доказательство - путь, на котором допуск расхождения заметно меньше самого пути.
    assert pose_keeper.GRIP_PROVE_M >= 4 * (
        pose_keeper.GRIP_SLACK_M + pose_keeper.GRIP_SHARE * pose_keeper.GRIP_PROVE_M
    )
    assert pose_keeper.GRIP_PROVE_DEG >= 4 * pose_keeper.GRIP_SLACK_DEG
    # За окно робот на рабочей скорости (0.15 м/с) успевает набрать путь доказательства.
    assert 0.15 * pose_keeper.GRIP_WINDOW_S >= pose_keeper.GRIP_PROVE_M
    # Ошибка счисления при допустимой доле пробуксовки на развороте в четверть оборота - то, что узел лечит сам (15°).
    assert pose_keeper.GRIP_SHARE * 90.0 <= 15.0


def test_grip_is_unknown_until_the_robot_really_drives() -> None:
    run = GripRun()
    assert run.guard.verdict is None
    for _ in range(30):  # стоит: колёса молчат, лидарная одометрия дрожит
        run.lidar = Pose(-2.0 + random.uniform(-0.015, 0.015), 1.0 + random.uniform(-0.015, 0.015), -75.0)
        run.tick()
    assert run.guard.verdict is None and run.said == []


def test_grip_is_proven_by_a_metre_driven_the_same_by_wheels_and_lidar() -> None:
    run = GripRun()
    run.tick()
    for _ in range(6):
        run.both(0.15)
    assert run.guard.verdict is None  # 0.9 м - ещё не доказательство
    said = run.both(0.15)
    assert run.guard.verdict is True
    assert "сошлись" in said and "счислению по колёсам верю" in said
    for _ in range(20):
        run.both(0.15, 0.0, 3.0)
    assert run.said == [said]  # сказано один раз


def test_grip_is_proven_by_a_turn_in_place_too() -> None:
    run = GripRun()
    run.tick()
    for _ in range(2):
        run.both(0.0, 0.0, 20.0)
    assert run.guard.verdict is None
    run.both(0.0, 0.0, 20.0)
    assert run.guard.verdict is True


def test_spinning_wheels_of_a_standing_robot_are_caught_at_once() -> None:
    """Робот на подставках: колёса едут 0.15 м/с, лидар стоит - расхождение видно с первого же отсчёта."""
    run = GripRun()
    run.tick()
    said = run.wheels_only(0.15)
    assert run.guard.verdict is False
    assert "разошлись" in said and "не верю" in said and "0.15 м" in said and "лидар - 0.00 м" in said
    # Медленнее, 0.08 м/с: за один отсчёт это ещё в допуске, за два - уже нет.
    slow = GripRun()
    slow.tick()
    assert slow.wheels_only(0.08) is None and slow.guard.verdict is None
    slow.wheels_only(0.08)
    assert slow.guard.verdict is False


def test_wheels_turning_in_place_without_the_robot_are_caught() -> None:
    run = GripRun()
    run.tick()
    run.wheels_only(0.0, 12.0)
    assert run.guard.verdict is False


def test_slow_creep_of_free_wheels_never_proves_grip() -> None:
    """Колёса на подставках ползут 1.5 см/с: за окно набегает больше допуска - не верим; доказательства нет никогда."""
    run = GripRun()
    run.tick()
    for _ in range(60):
        run.wheels_only(0.015)
        assert run.guard.verdict is not True
    assert run.guard.verdict is False


def test_carried_robot_is_a_disagreement_too() -> None:
    run = GripRun()
    run.tick()
    for _ in range(8):
        run.both(0.15)
    assert run.guard.verdict is True
    run.lidar_only(0.11)  # в допуске: 0.10 м и 15 % пройденного, чьей бы одометрией оно ни было насчитано
    assert run.guard.verdict is True
    run.lidar_only(0.4, 0.2, 25.0)  # подняли и понесли
    assert run.guard.verdict is False


def test_trust_comes_back_only_after_a_fresh_metre_of_agreement() -> None:
    run = GripRun()
    run.tick()
    for _ in range(3):
        run.wheels_only(0.2)
    assert run.guard.verdict is False
    for _ in range(6):  # поставили на пол и поехали: 0.9 м
        run.both(0.15)
        assert run.guard.verdict is False
    said = run.both(0.15)
    assert run.guard.verdict is True and "сошлись" in said
    assert [("разошлись" in line, "сошлись" in line) for line in run.said] == [(True, False), (False, True)]


def test_slip_inside_the_allowed_share_does_not_break_trust() -> None:
    """Колёса насчитывают на 8 % больше пути и поворота, чем лидар: это в допуске - счисление с такой ошибкой узел
    лечит по лидару сам."""
    run = GripRun()
    run.tick()
    for _ in range(40):
        run.wheel = step_pose(run.wheel, 0.2 * 1.08, 0.0, 6.0 * 1.08)
        run.lidar = step_pose(run.lidar, 0.2, 0.0, 6.0)
        run.tick()
    assert run.guard.verdict is True and len(run.said) == 1


def test_slip_beyond_the_share_is_caught_on_a_long_stretch() -> None:
    """Четверть пути колёса проскальзывают: на коротком отрезке это в допуске, на длинном - нет."""
    run = GripRun()
    run.tick()
    verdicts = []
    for _ in range(12):
        run.wheel = step_pose(run.wheel, 0.3 * 1.35)
        run.lidar = step_pose(run.lidar, 0.3)
        run.tick()
        verdicts.append(run.guard.verdict)
    assert False in verdicts and verdicts[-1] is not True


def test_slip_of_a_fifth_never_proves_grip() -> None:
    """Колёса насчитывают на 22 % больше лидара: до расхождения это дотягивает только на длинном отрезке, но
    доказательством не становится ни на каком - счисление с такой ошибкой узел по лидару уже не вылечит."""
    run = GripRun()
    run.tick()
    verdicts = []
    for _ in range(12):
        run.wheel = step_pose(run.wheel, 0.3 * 1.22)
        run.lidar = step_pose(run.lidar, 0.3)
        run.tick()
        verdicts.append(run.guard.verdict)
    assert True not in verdicts
    assert verdicts[:9] == [None] * 9 and verdicts[-1] is False


def test_turn_with_a_quarter_of_slip_never_proves_grip() -> None:
    """Разворот на месте: колёса насчитывают 20° за отсчёт, лидар - 16°. До расхождения дотягивает на шестом
    отсчёте, доказательством не становится ни на одном - хотя 45° по колёсам набирается уже на третьем."""
    run = GripRun()
    run.tick()
    verdicts = []
    for _ in range(6):
        run.wheel = step_pose(run.wheel, 0.0, 0.0, 20.0)
        run.lidar = step_pose(run.lidar, 0.0, 0.0, 16.0)
        run.tick()
        verdicts.append(run.guard.verdict)
    assert verdicts == [None, None, None, None, None, False]


def test_new_wheel_publisher_makes_grip_unknown_again() -> None:
    """ros2-control перезапустили: одометрия с нуля, прежний ряд с новым не сравнить, доказывать заново."""
    run = GripRun()
    run.tick()
    for _ in range(8):
        run.both(0.15)
    assert run.guard.verdict is True
    run.source, run.wheel = "0220bb", Pose(0.0, 0.0, 0.0)
    said = run.tick()
    assert run.guard.verdict is None and "издатель" in said
    run.both(0.15)
    assert run.guard.verdict is None  # скачок позы колёс между издателями расхождением не посчитан


def test_missing_wheel_reading_is_skipped_and_long_silence_starts_over() -> None:
    run = GripRun()
    run.tick()
    for _ in range(4):
        run.both(0.15)
    run.wheel = step_pose(run.wheel, 0.15)
    run.lidar = step_pose(run.lidar, 0.15)
    assert run.tick(wheel=False) is None  # колёс на этот отсчёт нет - отсчёт пропущен
    for _ in range(2):
        run.both(0.15)
    assert run.guard.verdict is True  # 1.05 м набралось через пропуск
    # Лидарная одометрия молчала дольше окна: что было между отсчётами, неизвестно - сравнивать их нельзя.
    quiet = GripRun()
    quiet.tick()
    for _ in range(5):
        quiet.both(0.15)
    quiet.wheel = step_pose(quiet.wheel, 3.0)
    quiet.tick(seconds=pose_keeper.GRIP_WINDOW_S + 1.0)
    assert quiet.guard.verdict is None and quiet.said == []


def test_lidar_clock_going_back_starts_the_comparison_over() -> None:
    run = GripRun()
    run.tick()
    for _ in range(5):
        run.both(0.15)
    run.stamp, run.lidar = 3.0, Pose(0.0, 0.0, 0.0)  # лидарная одометрия перезапущена, время сима с нуля
    assert run.tick(seconds=0.0) is None
    assert run.guard.verdict is None
    for _ in range(7):
        run.both(0.15)
    assert run.guard.verdict is True


def test_inherited_trust_needs_the_same_publisher() -> None:
    guard = pose_keeper.GripGuard()
    guard.inherit(True, GRIP_SOURCE)
    run = GripRun(guard)
    run.tick()
    assert guard.verdict is True  # короткий перезапуск узла: издатель тот же, доверие прежнее
    other = pose_keeper.GripGuard()
    other.inherit(True, "0220bb")
    run = GripRun(other)
    run.tick()
    assert other.verdict is None
    # Сторож уже видел колёса другого издателя: запись прежнего к ним не относится.
    seen = GripRun()
    seen.tick()
    seen.guard.inherit(True, "0220bb")
    assert seen.guard.verdict is None and seen.guard.source == GRIP_SOURCE
    # Своё расхождение этого запуска запись не перебивает.
    apart = GripRun()
    apart.tick()
    apart.wheels_only(0.3)
    apart.guard.inherit(True, GRIP_SOURCE)
    assert apart.guard.verdict is False


@pytest.mark.parametrize(
    "grip,why",
    [
        (None, "сцепление колёс не проверено"),
        (False, "колёса расходились с лидарной одометрией"),
    ],
)
def test_reckoning_is_refused_without_proven_grip(grip, why) -> None:
    pose, reason = reckon(anchored_state(wheel_grip=grip), step_pose(WHEEL_THEN, 1.0, 0.0, 20.0))
    assert pose is None and why in reason
    assert reckon(anchored_state(wheel_grip=True), step_pose(WHEEL_THEN, 1.0, 0.0, 20.0))[0] is not None


def test_record_with_a_broken_grip_field_is_not_trusted() -> None:
    for value in ("yes", 1, 0.0):
        record = dict(pose_keeper.asdict(anchored_state()), seq=3)
        record["wheel_grip"] = value
        body = json.dumps(record, ensure_ascii=False, sort_keys=True).encode("utf-8")
        assert pose_keeper.decode_slot(b"%08x " % zlib.crc32(body) + body) is None
    for value in (True, False, None):
        record = dict(pose_keeper.asdict(anchored_state()), seq=3)
        record["wheel_grip"] = value
        body = json.dumps(record, ensure_ascii=False, sort_keys=True).encode("utf-8")
        assert pose_keeper.decode_slot(b"%08x " % zlib.crc32(body) + body)[1].wheel_grip is value


def test_record_tells_whether_the_wheels_were_checked(trip: Trip, capsys: pytest.CaptureFixture) -> None:
    keeper = trip.boot()
    trip.update(keeper)
    for _ in range(5):
        trip.move(0.15, 0.0, 0.0)
        trip.update(keeper)
    assert trip.robot.recorded().wheel_grip is None  # 0.75 м: сцепление ещё не доказано
    for _ in range(4):
        trip.move(0.15, 0.0, 0.0)
        trip.update(keeper)
    assert trip.robot.recorded().wheel_grip is True
    assert "счислению по колёсам верю" in capsys.readouterr().err


def test_robot_on_stands_is_not_moved_by_its_spinning_wheels(trip: Trip, capsys: pytest.CaptureFixture) -> None:
    """Робот на подставках (#5379): колёса крутятся, он стоит. Узел перезапустили - поза остаётся, где была."""
    first = trip.boot()
    drive_and_record(trip, first)  # до подставок ездил по полу: сцепление доказано
    assert trip.robot.recorded().wheel_grip is True
    parked = trip.truth
    capsys.readouterr()
    trip.spin(0.2)
    trip.update(first)  # расхождение сторож видит по отсчёту лидарной одометрии после этого обновления
    assert "разошлись" in capsys.readouterr().err
    assert trip.robot.recorded().wheel_grip is True
    trip.spin(0.2)
    trip.update(first)
    state = trip.robot.recorded()
    # Поза не менялась, но запись переписана: в ней колёса этого кадра и пометка «не верить».
    assert state.wheel_grip is False and near(state.pose, parked) and near(state.wheel, trip.wheels.pose)
    for _ in range(3):
        trip.spin(0.2)
        trip.update(first)
    assert trip.robot.recorded().wheel_grip is False
    trip.robot.close_gracefully()
    for _ in range(7):
        trip.spin(0.2)
    second = trip.boot()
    trip.update(second, pose=parked)
    assert trip.robot.received == []
    log = capsys.readouterr().err
    assert "остаётся" in log and "колёса расходились с лидарной одометрией" in log


def test_robot_that_never_drove_is_not_reckoned(trip: Trip, capsys: pytest.CaptureFixture) -> None:
    """С запуска ros2-control робот при живом узле не ехал: едут ли колёса вместе с ним, никто не проверял."""
    first = trip.boot()
    trip.update(first)
    for _ in range(3):
        trip.move(0.0, 0.0, 0.0)
        trip.update(first)
    assert trip.robot.recorded().wheel_grip is None
    closed_at = trip.truth
    trip.robot.close_gracefully()
    trip.move(0.6, 0.0, 30.0, seconds=6.0)
    second = trip.boot()
    trip.update(second, pose=closed_at)
    assert trip.robot.received == []
    log = capsys.readouterr().err
    assert "остаётся" in log and "сцепление колёс не проверено" in log


def test_trust_survives_a_quick_restart_but_not_a_long_stop(trip: Trip) -> None:
    second, _ = restart_gracefully(trip)
    trip.cruise()
    trip.node_update(second)
    trip.drive(pose_keeper.UPDATE_PERIOD_S)
    trip.node_update(second)
    assert trip.robot.recorded().boot == "boot-2" and trip.robot.recorded().wheel_grip is True
    # Узел стоял дольше, чем сторож верит счислению: за это время робота могли поднять - доказывать заново.
    trip.robot.close_gracefully()
    trip.unix += pose_keeper.WHEEL_MAX_AGE_S + 5.0
    trip.wheels.now += pose_keeper.WHEEL_MAX_AGE_S + 5.0
    third = trip.boot()
    trip.update(third)
    trip.move(0.0, 0.0, 0.0)
    trip.update(third)
    assert trip.robot.recorded().boot == "boot-3" and trip.robot.recorded().wheel_grip is None


def test_keeper_without_lidar_odometry_never_trusts_the_wheels(trip: Trip, capsys: pytest.CaptureFixture) -> None:
    trip.lidar_silent = True
    first = trip.boot()
    drive_and_record(trip, first)
    assert trip.robot.recorded().wheel is not None and trip.robot.recorded().wheel_grip is None
    closed_at = trip.truth
    trip.robot.close_gracefully()
    trip.move(0.6, 0.0, 30.0, seconds=6.0)
    second = trip.boot()
    trip.update(second, pose=closed_at)
    assert trip.robot.received == []
    assert "сцепление колёс не проверено" in capsys.readouterr().err


def test_node_feeds_the_grip_guard_one_lidar_odometry_message_per_update() -> None:
    code = inspect.getsource(pose_keeper.run_node)
    assert "arguments.lidar_odom_topic" in code
    # Ворота: одно сообщение лидарной одометрии на обновление узла, поток 10 Гц сторож не будит.
    assert "callback_group=lidar_gate" in code and "lidar_gate.open()" in code
    assert "keeper.on_lidar_odometry(" in code
    source = KEEPER_PATH.read_text(encoding="utf-8")
    assert '"--lidar-odom-topic"' in source and pose_keeper.DEFAULT_LIDAR_ODOM_TOPIC == "/odom"


def test_start_script_gives_the_keeper_the_odometry_topic_of_the_node() -> None:
    code = START_SCRIPT.read_text(encoding="utf-8")
    assert 'odom_topic:=*) POSE_KEEPER_ARGS+=(--lidar-odom-topic "${launch_arg#odom_topic:=}") ;;' in code
    # Ключ понимают только supervise и run: он добавляется после start-pose.
    assert (
        code.index("pose_keeper.py start-pose")
        < code.index("--lidar-odom-topic")
        < code.index("pose_keeper.py supervise")
    )
    compose = (ROOT / "docker" / "main" / "docker-compose.yaml").read_text(encoding="utf-8")
    assert "- odom_topic:=/odom" in compose


def test_lidar_sample_fresher_than_the_wheels_is_matched_by_carrying_the_wheels_ahead(trip: Trip) -> None:
    """Отсчёт лидарной одометрии на четверть секунды свежее последнего отсчёта колёс (стоя они берутся раз в
    0.25 с): колёса продолжаются своей скоростью до его времени, а не пропускаются."""
    keeper = trip.boot()
    trip.cruise(0.2)
    trip.lidar_silent = True
    trip.update(keeper)
    lag = 0.25
    assert pose_keeper.WHEEL_NEAREST_S < lag <= pose_keeper.GRIP_REACH_S
    for _ in range(8):
        trip.drive(1.0)
        trip.update(keeper)
        keeper.on_lidar_odometry(trip.stamp + lag, pose_keeper.advance(trip.lidar, trip.wheels.rate, lag))
    assert keeper.grip.verdict is True
    assert trip.asked_last(pose_keeper.GRIP_REACH_S) == (trip.stamp + lag, pose_keeper.GRIP_REACH_S)
