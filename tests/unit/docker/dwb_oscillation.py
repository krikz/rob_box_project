"""Модель Oscillation для записей #4475 и #4682. Тесты не загружают ROS.

Nav2: nav2_dwb_controller/dwb_critics/src/oscillation.cpp. В 1.1.20 (Humble, a0970867)
курсы вычитались напрямую. В 1.5.4 (Lyrical, c98a7dba) resetAvailable берёт кратчайший
поворот, в том числе через ±π. Порядок в обоих: оценить образцы по прежним флагам,
в debrief выбранной команды записать новые флаги и только потом проверить сброс.

SHA256 исходника (LF):
1.1.20: 0cc39942d7b18e35610a6cccc4c0dc68f93baae88ffa9e146127f553c3249dae
1.5.4: ffaf6e6e5354ddb6dea49a4339d0c6985c0edb0c1117325d552963dfcff4b4e8
"""

from __future__ import annotations

import math


def turn_angle(yaw: float, reference: float) -> float:
    """Модуль angles::shortest_angular_distance; на границе знак π не важен."""
    return abs(math.remainder(yaw - reference, math.tau))


class Trend:
    """Копия OscillationCritic::CommandTrend."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.sign = 0
        self.positive_only = False
        self.negative_only = False

    def update(self, velocity: float) -> bool:
        flag_set = False
        if velocity < 0.0:
            if self.sign > 0:
                self.negative_only = True
                flag_set = True
            self.sign = -1
        elif velocity > 0.0:
            if self.sign < 0:
                self.positive_only = True
                flag_set = True
            self.sign = 1
        return flag_set

    def is_oscillating(self, velocity: float) -> bool:
        return (self.positive_only and velocity < 0.0) or (self.negative_only and velocity > 0.0)

    def has_sign_flipped(self) -> bool:
        return self.positive_only or self.negative_only


class Oscillation:
    """Копия OscillationCritic: prepare, scoreTrajectory, debrief, resetAvailable. Без ROS; vy у робота нет."""

    def __init__(
        self,
        oscillation_reset_dist: float = 0.05,
        oscillation_reset_angle: float = 0.2,
        oscillation_reset_time: float = -1.0,
        x_only_threshold: float = 0.05,
    ) -> None:
        self.reset_dist = oscillation_reset_dist
        self.reset_angle = oscillation_reset_angle
        self.reset_time = oscillation_reset_time
        self.x_only_threshold = x_only_threshold
        self.x_trend = Trend()
        self.theta_trend = Trend()
        self.pose = (0.0, 0.0, 0.0)
        self.prev_stationary_pose = (0.0, 0.0, 0.0)
        self.prev_reset_time = 0.0
        self.flag_times: list[float] = []  # когда взводился флаг — для тестов, в критике такого поля нет

    def prepare(self, pose) -> None:
        self.pose = tuple(pose)

    def rejects(self, vx: float, wz: float) -> bool:
        return self.x_trend.is_oscillating(vx) or self.theta_trend.is_oscillating(wz)

    def debrief(self, vx: float, wz: float, now: float) -> None:
        flag_set = self.x_trend.update(vx)
        if self.x_only_threshold < 0.0 or abs(vx) <= self.x_only_threshold:
            flag_set |= self.theta_trend.update(wz)
        if flag_set:
            self.prev_stationary_pose = self.pose
            self.prev_reset_time = now
            self.flag_times.append(now)
        if self.x_trend.has_sign_flipped() or self.theta_trend.has_sign_flipped():
            if self._reset_available(now):
                self.x_trend.reset()
                self.theta_trend.reset()

    def _reset_available(self, now: float) -> bool:
        if self.reset_dist >= 0.0:
            x_diff = self.pose[0] - self.prev_stationary_pose[0]
            y_diff = self.pose[1] - self.prev_stationary_pose[1]
            if x_diff * x_diff + y_diff * y_diff > self.reset_dist * self.reset_dist:
                return True
        if self.reset_angle >= 0.0:
            if turn_angle(self.pose[2], self.prev_stationary_pose[2]) > self.reset_angle:
                return True
        if self.reset_time >= 0.0:
            if now - self.prev_reset_time > self.reset_time:
                return True
        return False
