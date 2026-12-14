"""Unit-тесты ``streams.alerts`` (robot_alert evaluation, чистая логика)."""

from __future__ import annotations

import re
from pathlib import Path

import pytest

from rob_box_quest.streams.alerts import (
    Alert,
    AlertThresholds,
    CODE_BATTERY_LOW,
    CODE_ROBOT_STUCK,
    CODE_WIFI_WEAK,
    LEVEL_ERROR,
    LEVEL_WARN,
    evaluate_alerts,
)


# Короткие выдержки для тестов — иначе каждый тест с hold ждал бы 10 с.
QUICK = AlertThresholds(
    battery_low_pct=20,
    battery_hysteresis_pct=5,
    wifi_weak_dbm=-75,
    wifi_hysteresis_dbm=5,
    stuck_timeout_s=3.0,
    stuck_cmd_eps=0.05,
    hold_ms=0,  # для большинства тестов: выдержка не нужна
)


# --- BATTERY_LOW ------------------------------------------------------------


def test_battery_low_raises_at_threshold():
    alerts = evaluate_alerts(
        now_ms=1000, thresholds=QUICK, battery_pct=20
    )
    codes = [a.code for a in alerts]
    assert CODE_BATTERY_LOW in codes
    assert alerts[0].level == LEVEL_WARN


def test_battery_low_above_threshold_is_clean():
    alerts = evaluate_alerts(
        now_ms=1000, thresholds=QUICK, battery_pct=21
    )
    assert alerts == []


def test_battery_low_hysteresis_clears_at_low_plus_hyst():
    """При pct=20 активен; на pct=25 (low + 5) уже снимается."""
    # 1) поднимаем алёрт.
    raised = evaluate_alerts(
        now_ms=1000, thresholds=QUICK, battery_pct=20
    )
    battery_alert = next(a for a in raised if a.code == CODE_BATTERY_LOW)

    # 2) сразу после подъёма pct=24 — ещё активен (ниже low+hyst=25).
    still_active = evaluate_alerts(
        now_ms=2000,
        thresholds=QUICK,
        battery_pct=24,
        prev_alerts=[battery_alert],
    )
    assert any(a.code == CODE_BATTERY_LOW for a in still_active)

    # 3) pct=25 — снят.
    cleared = evaluate_alerts(
        now_ms=3000,
        thresholds=QUICK,
        battery_pct=25,
        prev_alerts=[battery_alert],
    )
    assert cleared == []


def test_battery_low_no_data_no_alert():
    """battery_pct=-1 (sentinel «нет источника») → алёрта нет."""
    alerts = evaluate_alerts(now_ms=1000, thresholds=QUICK, battery_pct=-1)
    assert alerts == []


def test_battery_low_hold_blocks_below_threshold():
    """Выдержка 10 с: алёрт НЕ поднимается сразу, только после hold.

    QuestNode хранит prev_alerts между тиками и передаёт их; первый
    тик, на котором условие появилось, ещё не имеет prev (since_ms
    неизвестен), но в нашем API мы зашиваем since_ms=now_ms на
    первом появлении. Тест имитирует «первое появление» через явный
    prev_alert с since_ms=now_0.
    """
    with_hold = AlertThresholds(hold_ms=10_000)
    seed = Alert(code=CODE_BATTERY_LOW, level=LEVEL_WARN, since_ms=0)
    # Тик +5 с: ещё не прошёл.
    mid = evaluate_alerts(
        now_ms=5_000,
        thresholds=with_hold,
        battery_pct=10,
        prev_alerts=[seed],
    )
    assert mid == []
    # Тик +11 с: поднялся.
    held = evaluate_alerts(
        now_ms=11_000,
        thresholds=with_hold,
        battery_pct=10,
        prev_alerts=[seed],
    )
    assert any(a.code == CODE_BATTERY_LOW for a in held)


def test_battery_low_args_pct_passed_through():
    alerts = evaluate_alerts(now_ms=1000, thresholds=QUICK, battery_pct=12)
    battery = next(a for a in alerts if a.code == CODE_BATTERY_LOW)
    assert battery.args["pct"] == 12


# --- WIFI_WEAK --------------------------------------------------------------


def test_wifi_weak_raises_at_threshold():
    alerts = evaluate_alerts(
        now_ms=1000, thresholds=QUICK, wifi_rssi=-75
    )
    assert any(a.code == CODE_WIFI_WEAK for a in alerts)


def test_wifi_weak_above_threshold_is_clean():
    alerts = evaluate_alerts(
        now_ms=1000, thresholds=QUICK, wifi_rssi=-74
    )
    assert alerts == []


def test_wifi_weak_hysteresis_clears_at_weak_plus_hyst():
    """При rssi=-75 активен; на rssi=-70 (-75 + 5) снимается."""
    raised = evaluate_alerts(
        now_ms=1000, thresholds=QUICK, wifi_rssi=-75
    )
    wifi_alert = next(a for a in raised if a.code == CODE_WIFI_WEAK)

    cleared = evaluate_alerts(
        now_ms=2000,
        thresholds=QUICK,
        wifi_rssi=-70,
        prev_alerts=[wifi_alert],
    )
    assert cleared == []


def test_wifi_weak_no_data_no_alert():
    """wifi_rssi=0 (sentinel «нет источника») → алёрта нет."""
    alerts = evaluate_alerts(now_ms=1000, thresholds=QUICK, wifi_rssi=0)
    assert alerts == []


# --- ROBOT_STUCK ------------------------------------------------------------


def test_robot_stuck_raises_when_cmd_present_and_odom_static():
    """cmd есть, odom_motion_s >= timeout → алёрт."""
    alerts = evaluate_alerts(
        now_ms=1000,
        thresholds=QUICK,
        cmd_vel_linear=0.5,
        cmd_vel_angular=0.0,
        odom_motion_s=3.0,
    )
    stuck = next(a for a in alerts if a.code == CODE_ROBOT_STUCK)
    assert stuck.level == LEVEL_ERROR


def test_robot_stuck_clears_when_odom_moves():
    """Алёрт был поднят; odom_motion_s=0 (только что двигался) → снят."""
    stuck = Alert(
        code=CODE_ROBOT_STUCK, level=LEVEL_ERROR, since_ms=0,
    )
    cleared = evaluate_alerts(
        now_ms=2000,
        thresholds=QUICK,
        cmd_vel_linear=0.5,
        cmd_vel_angular=0.0,
        odom_motion_s=0.0,
        prev_alerts=[stuck],
    )
    assert cleared == []


def test_robot_stuck_no_command_no_alert():
    """Команды нет → алёрта быть не может, даже если odom стоит."""
    alerts = evaluate_alerts(
        now_ms=1000,
        thresholds=QUICK,
        cmd_vel_linear=0.0,
        cmd_vel_angular=0.0,
        odom_motion_s=99.0,
    )
    assert alerts == []


def test_robot_stuck_command_below_eps_no_alert():
    """Мизерная команда (< stuck_cmd_eps) → не считается «поехали»."""
    alerts = evaluate_alerts(
        now_ms=1000,
        thresholds=QUICK,
        cmd_vel_linear=0.01,  # ниже дефолтного eps=0.05
        cmd_vel_angular=0.0,
        odom_motion_s=10.0,
    )
    assert alerts == []


def test_robot_stuck_no_odom_no_alert():
    """Odom не приходил → не выдумываем «не едет»."""
    alerts = evaluate_alerts(
        now_ms=1000,
        thresholds=QUICK,
        cmd_vel_linear=0.5,
        cmd_vel_angular=0.0,
        odom_motion_s=None,
    )
    assert alerts == []


def test_robot_stuck_below_timeout_no_alert():
    """Odom стоит 1 с (< timeout=3) → ещё не stuck."""
    alerts = evaluate_alerts(
        now_ms=1000,
        thresholds=QUICK,
        cmd_vel_linear=0.5,
        cmd_vel_angular=0.0,
        odom_motion_s=1.0,
    )
    assert alerts == []


def test_robot_stuck_does_not_require_hold():
    """ROBOT_STUCK выдержкой не ограничен: stuck_timeout_s уже играет роль."""
    with_hold = AlertThresholds(hold_ms=10_000)
    alerts = evaluate_alerts(
        now_ms=1_000,  # всего 1 с с начала → hold НЕ прошёл
        thresholds=with_hold,
        cmd_vel_linear=0.5,
        cmd_vel_angular=0.0,
        odom_motion_s=4.0,  # но stuck_timeout_s уже превышен
    )
    assert any(a.code == CODE_ROBOT_STUCK for a in alerts)


# --- Мульти-алёрт + стабильность since_ms -----------------------------------


def test_since_ms_preserved_while_alert_remains_active():
    """При повторных вызовах с активным prev since_ms не сбрасывается."""
    raised = evaluate_alerts(now_ms=1000, thresholds=QUICK, battery_pct=10)
    first = next(a for a in raised if a.code == CODE_BATTERY_LOW)

    second = evaluate_alerts(
        now_ms=5000,
        thresholds=QUICK,
        battery_pct=10,
        prev_alerts=[first],
    )
    again = next(a for a in second if a.code == CODE_BATTERY_LOW)
    assert again.since_ms == first.since_ms == 1000


def test_multiple_alerts_can_coexist():
    alerts = evaluate_alerts(
        now_ms=1000,
        thresholds=QUICK,
        battery_pct=10,
        wifi_rssi=-80,
        cmd_vel_linear=0.5,
        cmd_vel_angular=0.0,
        odom_motion_s=5.0,
    )
    codes = {a.code for a in alerts}
    assert CODE_BATTERY_LOW in codes
    assert CODE_WIFI_WEAK in codes
    assert CODE_ROBOT_STUCK in codes
    assert len(alerts) == 3


def test_unknown_code_does_not_break_diff():
    """prev_alerts может содержать Alert'ы с неизвестными кодами
    (от старой версии сервера / клиента) — функция их просто игнорирует."""
    strange = Alert(code="UNKNOWN_FUTURE", level=LEVEL_WARN, since_ms=0)
    alerts = evaluate_alerts(
        now_ms=1000,
        thresholds=QUICK,
        battery_pct=10,
        prev_alerts=[strange],
    )
    assert any(a.code == CODE_BATTERY_LOW for a in alerts)


# --- Дефолт порога заряда дублирует таблицу статуса клиента -----------------

STATUS_CELLS_TS = Path(__file__).resolve().parents[3] / "webxr_client" / "src" / "scene" / "status_cells.ts"


def test_default_thresholds_match_status_hud_constants():
    """Дефолт порога заряда совпадает с ``BATTERY_LOW_PCT`` клиента: по нему красится ячейка «ЗАРЯД» (R8).

    Порог Wi-Fi (−75 дБм) живёт только на сервере: ячейки Wi-Fi на мостике нет, узел читает уровень сигнала
    у своей машины, а не у робота (#5768).
    """
    defaults = AlertThresholds()
    assert defaults.battery_low_pct == 20
    assert defaults.wifi_weak_dbm == -75
    assert defaults.hold_ms == 10_000  # из задания
    assert defaults.stuck_timeout_s == 3.0  # из задания

    cells = STATUS_CELLS_TS.read_text(encoding="utf-8")
    client_low = re.search(r"^export const BATTERY_LOW_PCT = (\d+);$", cells, re.MULTILINE)
    assert client_low is not None, "в status_cells.ts нет BATTERY_LOW_PCT — сверять порог заряда не с чем"
    assert int(client_low.group(1)) == defaults.battery_low_pct
    assert "WIFI_WEAK_DBM" not in cells, "порог Wi-Fi на клиенте не нужен: ячейки Wi-Fi в таблице нет (#5768)"


@pytest.mark.parametrize("pct", [-1, -100, None])
def test_battery_sentinel_or_none_yields_no_alert(pct):
    """Любой «нет данных» → никакой ложной тревоги."""
    alerts = evaluate_alerts(now_ms=1000, thresholds=QUICK, battery_pct=pct)
    assert alerts == []


# --- Граничные значения hold/hysteresis ------------------------------------
#
# (voice-vr 18, DoD: «hold/hysteresis на граничных значениях
# now_ms - prev.since_ms»). Проверяем ровно-в-точку-в-точку и ±1 мс:
#  - ровно hold_ms → алёрт поднят (>=, не >);
#  - hold_ms - 1 → ещё не поднят.


@pytest.mark.parametrize("delta_ms", [9999, 10_000, 10_001])
def test_battery_low_hold_boundary(delta_ms):
    """Граничные значения ``now_ms - prev.since_ms`` относительно hold_ms."""
    thresholds = AlertThresholds(hold_ms=10_000)
    seed = Alert(code=CODE_BATTERY_LOW, level=LEVEL_WARN, since_ms=0)
    alerts = evaluate_alerts(
        now_ms=delta_ms,
        thresholds=thresholds,
        battery_pct=10,
        prev_alerts=[seed],
    )
    if delta_ms >= 10_000:
        assert any(a.code == CODE_BATTERY_LOW for a in alerts)
    else:
        assert alerts == []


@pytest.mark.parametrize("delta_ms", [9999, 10_000, 10_001])
def test_wifi_weak_hold_boundary(delta_ms):
    """Граничные значения ``now_ms - prev.since_ms`` для WIFI_WEAK."""
    thresholds = AlertThresholds(hold_ms=10_000)
    seed = Alert(code=CODE_WIFI_WEAK, level=LEVEL_WARN, since_ms=0)
    alerts = evaluate_alerts(
        now_ms=delta_ms,
        thresholds=thresholds,
        wifi_rssi=-80,
        prev_alerts=[seed],
    )
    if delta_ms >= 10_000:
        assert any(a.code == CODE_WIFI_WEAK for a in alerts)
    else:
        assert alerts == []


@pytest.mark.parametrize("pct", [24, 25, 26])
def test_battery_low_hysteresis_boundary(pct):
    """Граничные значения pct вокруг ``low + hysteresis = 25``.

    При prev-алёрте: pct=24 ещё активен (< 25), pct=25 уже снят (>= 25).
    """
    raised = evaluate_alerts(now_ms=1000, thresholds=QUICK, battery_pct=20)
    battery_alert = next(a for a in raised if a.code == CODE_BATTERY_LOW)
    alerts = evaluate_alerts(
        now_ms=2000,
        thresholds=QUICK,
        battery_pct=pct,
        prev_alerts=[battery_alert],
    )
    if pct < 25:
        assert any(a.code == CODE_BATTERY_LOW for a in alerts)
    else:
        assert alerts == []


@pytest.mark.parametrize("rssi", [-71, -70, -69])
def test_wifi_weak_hysteresis_boundary(rssi):
    """Граничные значения rssi вокруг ``weak + hysteresis = -70``."""
    raised = evaluate_alerts(now_ms=1000, thresholds=QUICK, wifi_rssi=-75)
    wifi_alert = next(a for a in raised if a.code == CODE_WIFI_WEAK)
    alerts = evaluate_alerts(
        now_ms=2000,
        thresholds=QUICK,
        wifi_rssi=rssi,
        prev_alerts=[wifi_alert],
    )
    if rssi < -70:
        assert any(a.code == CODE_WIFI_WEAK for a in alerts)
    else:
        assert alerts == []
