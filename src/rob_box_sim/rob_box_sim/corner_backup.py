"""Выезд из угла задним ходом (#4607). Чистая функция, без ROS (ADR-0148).

В тупике уже двух ``turn_clearance`` развернуться нельзя: recovery Nav2 по умолчанию
крутит Spin в стену (``navigate_*`` RoundRobin: Spin раньше BackUp). Решение здесь,
не в тексте промпта и не в новой константе «под один угол».

Порог — тот же, что у защиты ``rob_box_teleop.proximity.Thresholds.stop_m`` (0.20 м
в коридоре хода) и у ``coverage_plan.GUARD_STOP_M``. Впереди ближе порога, сзади
не ближе — ``backup``. Иначе ``spin``: открытое место и задний тупик не меняются.

В дерево NavigateToPose эта формула не вшивается. Humble Nav2 1.1.20 /
BehaviorTree.CPP v3 не знал узел Script (прогон 18:47Z: «Node not recognized:
Script», bt_navigator не активировался). В BehaviorTree.CPP 4 (деревья Lyrical —
BTCPP_format 4) Script есть с 4.0.1 — перенос в дерево кандидат (опись уборки §12.2),
без опыта в симе не трогать. Зазоры в дерево не приходят, поэтому
выбор по ним невозможен. Recovery отъезжает штатным узлом BackUp v3
без условия по зазорам (Gate 2 21.11: без отъезда робот 130 с стоял в стопе guard);
сзади lethal проверка столкновения BackUp отказывает, и тем же заходом идёт ход
вперёд (#5593); заперто и там — ход переходит к Spin.
С отъезда начинает каждая цель: восстановления NavigateToPose — лестница отъезд,
Spin, отъезд, Wait, и между целями она ничего не помнит (#5570,
``tests/unit/docker/test_recovery_order.py``).
"""

from __future__ import annotations

BACKUP = "backup"
SPIN = "spin"

#: Зеркало ``proximity.Thresholds.stop_m`` и ``coverage_plan.GUARD_STOP_M``.
#: Сим не импортирует teleop (песочница); равенство держит тест.
STOP_M = 0.20


def corner_escape(ahead_m: float, behind_m: float, stop_m: float = STOP_M) -> str:
    """``backup``, если впереди ближе ``stop_m``, а сзади нет. Иначе ``spin``.

    ``ahead_m`` / ``behind_m`` — зазор от корпуса по ходу и против хода, м.
    Отрицательный зазор — препятствие уже в корпусе, это тоже ближе порога.
    ``None`` и нечисло — нет измерения, Spin не подменяется.
    """
    if stop_m <= 0.0:
        raise ValueError(f"stop_m > 0, получено {stop_m}")
    try:
        ahead = float(ahead_m)
        behind = float(behind_m)
    except (TypeError, ValueError):
        return SPIN
    if ahead != ahead or behind != behind:  # NaN
        return SPIN
    if ahead < stop_m and not behind < stop_m:
        return BACKUP
    return SPIN
