"""Сторож локализации (#5379, шаг 2): нет живой локализации — автономия стоит. Чистое решение, без ROS.

Признаки — оба уже ходят по сети робота:

* ``/odom`` (``icp_odometry`` в контейнере ``rtabmap``) молчит дольше ``odom_gap_s`` — контейнер упал или
  перезапускается (выкатка, ``process_guard``). Позу робота в ``map`` в это время никто не ведёт;
* ``/rtabmap/localization_pose`` молчит дольше ``loc_gap_s`` при живом ``/odom`` — упал или завис сам узел карты.
  Узел отдаёт её на каждое обновление карты (``pub_loc_pose_only_when_localizing: false``), около 1 Гц; в съёмке
  большой карты обновление доходит до 2–4 с (#5307), поэтому порог по умолчанию — 10 с.

Закрыт — нода-сторож отменяет цели ``navigate_to_pose`` / ``navigate_through_poses`` / ``follow_path`` и шлёт ноль
скорости от имени Nav2. Пульт и руль шлема не трогает: руками робота вести можно и без карты.

Открывается — когда ``/odom`` идёт ровно не меньше ``open_steady_s`` и после закрытия пришла
``localization_pose``: узел обработал кадр и взял позу (из базы или поправленную по колёсам сторожем позы, #5731).
Робот к этому моменту стоит, поэтому поза верна. При старте ноды сторож закрыт, пока не выполнено то же условие.
"""

from __future__ import annotations

from dataclasses import dataclass, replace

#: Причины закрытия — для журнала.
REASON_START = "start"
REASON_ODOM_GAP = "odom_gap"
REASON_LOC_GAP = "loc_gap"


@dataclass(frozen=True)
class GuardConfig:
    odom_gap_s: float = 0.5
    loc_gap_s: float = 10.0
    open_steady_s: float = 1.0


@dataclass(frozen=True)
class GuardState:
    closed: bool = True
    reason: str = REASON_START
    closed_at: float | None = None
    odom_streak_since: float | None = None  # начало непрерывного потока /odom
    odom_last: float | None = None
    loc_last: float | None = None
    loc_since_close: bool = False  # пришла ли localization_pose после закрытия


@dataclass(frozen=True)
class GuardDecision:
    state: GuardState
    changed: bool = False
    note: str = ""


def on_odom(state: GuardState, now: float, config: GuardConfig) -> GuardState:
    """Пришло ``/odom``. Разрыв больше порога начинает поток заново."""
    if state.odom_last is None or now - state.odom_last > config.odom_gap_s:
        return replace(state, odom_streak_since=now, odom_last=now)
    return replace(state, odom_last=now)


def on_loc(state: GuardState, now: float) -> GuardState:
    """Пришла ``/rtabmap/localization_pose``."""
    return replace(state, loc_last=now, loc_since_close=state.loc_since_close or state.closed)


def _close(state: GuardState, now: float, reason: str, note: str) -> GuardDecision:
    closed = replace(state, closed=True, reason=reason, closed_at=now, loc_since_close=False)
    return GuardDecision(closed, True, note)


def tick(state: GuardState, now: float, config: GuardConfig) -> GuardDecision:
    """Один такт: закрыть, открыть или оставить как есть."""
    odom_age = None if state.odom_last is None else now - state.odom_last
    if not state.closed:
        if odom_age is None or odom_age > config.odom_gap_s:
            age = "никогда" if odom_age is None else f"{odom_age:.2f} с"
            return _close(state, now, REASON_ODOM_GAP, f"/odom молчит {age} (порог {config.odom_gap_s:g} с)")
        loc_age = None if state.loc_last is None else now - state.loc_last
        if loc_age is None or loc_age > config.loc_gap_s:
            age = "никогда" if loc_age is None else f"{loc_age:.1f} с"
            return _close(
                state, now, REASON_LOC_GAP, f"/rtabmap/localization_pose молчит {age} (порог {config.loc_gap_s:g} с)"
            )
        return GuardDecision(state)
    steady = (
        odom_age is not None
        and odom_age <= config.odom_gap_s
        and state.odom_streak_since is not None
        and now - state.odom_streak_since >= config.open_steady_s
    )
    if steady and state.loc_since_close:
        held = "" if state.closed_at is None else f" после {now - state.closed_at:.1f} с закрытия"
        opened = replace(state, closed=False, closed_at=None, loc_since_close=False)
        return GuardDecision(opened, True, f"локализация жива{held}: /odom ровно, поза узла пришла")
    return GuardDecision(state)
