"""Oscillation блокирует реверс курса на стоянке у цели (#4682).

Повтор M1 (m1repeat_20261118T222220Z, Nav2 1.1.20): на стоянке 22:27:38..22:28:09
команда прыгала wz −0.6 ↔ +0.3 при vx=0, XY не двигался. В /evaluation части тактов
положительная полуось wz оборвана на Oscillation. Ниже не воспроизведение /cmd_vel,
а пример на тех же скоростях: в debrief попадает только допустимая команда.

Модель Nav2 1.5.4 общая с #4475 (dwb_oscillation.py). Изолируем сброс по углу:
как в повторе M1, сброс по времени выключен. Это не настройка робота сегодня.
"""

from __future__ import annotations

import pytest
from dwb_oscillation import Oscillation


def _reverse_blocked(critic: Oscillation, yaws: tuple[float, ...], direction: int = 1) -> list[tuple[bool, bool]]:
    """Запрет возврата к начальному знаку wz до и после debrief каждого такта."""
    result = []
    reverse = direction * 0.3
    for tick, yaw in enumerate(yaws):
        critic.prepare((0.0, 0.0, direction * yaw))
        chosen = reverse if tick == 0 else direction * -0.6
        assert not critic.rejects(0.0, chosen), "нельзя выбирать отвергнутую команду"
        before = critic.rejects(0.0, reverse)
        critic.debrief(0.0, chosen, now=0.05 * tick)
        result.append((before, critic.rejects(0.0, reverse)))
    return result


STALL = (0.0, 0.02, -0.02)


def test_current_rules_reject_the_yaw_reverse_while_standing():
    # Смена знака на втором такте. Оттуда до третьего — 0.04 рад при пороге 0.2.
    assert _reverse_blocked(Oscillation(), STALL) == [(False, False), (False, True), (True, True)]


def test_reset_angle_below_the_stall_swing_lets_the_reverse_through():
    # Поворот на 0.04 рад снимает флаг при пороге 0.03, но только ДЛЯ СЛЕДУЮЩЕГО такта.
    assert _reverse_blocked(Oscillation(oscillation_reset_angle=0.03), STALL)[-1] == (True, False)
    assert _reverse_blocked(Oscillation(oscillation_reset_angle=0.03), (0.0, 0.0, 0.0))[-1] == (True, True)


def test_x_only_threshold_does_not_help_while_standing():
    # На стоянке |vx|=0. При отрицательном пороге wz отслеживается и на ходу.
    for threshold in (0.0, -1.0):
        assert _reverse_blocked(Oscillation(x_only_threshold=threshold), STALL)[-1] == (True, True)


@pytest.mark.parametrize("direction", [-1, 1])
def test_crossing_pi_is_not_a_full_turn(direction):
    # Сверено с OscillationCritic 1.5.4: от взвода на −3.10 до +3.10 всего 0.083 рад,
    # до +2.90 уже 0.283 рад. Сбрасывать запрет при самом переходе через ±π рано.
    assert _reverse_blocked(Oscillation(), (-3.11, -3.10, 3.10, 2.90), direction) == [
        (False, False),
        (False, True),
        (True, True),
        (True, False),
    ]
