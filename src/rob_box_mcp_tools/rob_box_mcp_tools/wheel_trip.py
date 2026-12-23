#!/usr/bin/env python3
"""wheel_trip.py - «как моторы?»: последняя поездка по журналу колёс (#4283).

Драйвер VESC (vesc_nexus) раз в 15 с хода пишет в журнал ``ros2-control`` строку logfmt ``wheel_telemetry``: средний и
пиковый ток каждого колеса, доля времени у потолка регулятора, напряжение батареи (поля -
``docs/packages/vesc_nexus/VESC_MCCONF.md``). Стоящий робот не пишет ничего. Журнал лежит в Loki, запрос делает тул
``vesc_telemetry`` (``tools/ros_admin.py``). Здесь чистая часть: разбор строк, отбор последней поездки, готовая фраза.
Числа и вывод «какое колесо тугое» считает код, модель их не выдумывает (ADR-0148).
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from statistics import median
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

from .ros_introspect import WHEEL_JOINTS, WHEEL_ORDER, WHEEL_TITLES

#: Строки сводки в Loki; ``window_s=`` отсекает строку старта драйвера («wheel_telemetry line every 15 s of motion»).
TRIP_QUERY = '{container="ros2-control"} |= "wheel_telemetry window_s="'
#: Глубина поиска и потолок числа строк (480 строк - два часа хода подряд).
TRIP_LOOKBACK_H = 24
TRIP_ROWS_MAX = 480
#: Пауза между строками длиннее этой - уже другая поездка.
TRIP_GAP_S = 120.0
#: Колесо тугое, если его ток во столько раз и на столько ампер больше медианы остальных. По журналу 22-23.12.2026 левое
#: заднее (#6750) даёт 2-5 раз, разброс исправных колёс - до 1,5.
TIGHT_RATIO = 1.8
TIGHT_MARGIN_A = 0.05
#: Доля хода у потолка регулятора, с которой о ней стоит говорить.
AT_LIMIT_MIN = 0.01

#: Имя колеса в журнале драйвера (joint без ``_wheel_joint``) -> метка колеса.
_LOG_WHEELS: Dict[str, str] = {joint.replace("_wheel_joint", ""): label for joint, label in WHEEL_JOINTS.items()}
_FIELD_RE = re.compile(r"(\w+)=([-+]?\d+(?:\.\d+)?)")


@dataclass(frozen=True)
class Window:
    """Одна строка сводки: конец окна (unix-время), секунды хода, наименьшее напряжение и поля крутившихся колёс."""

    at: float
    moving_s: float
    battery_v: Optional[float]
    wheels: Dict[str, Dict[str, float]]


def rows_from_loki(body: Dict[str, Any]) -> List[Tuple[float, str]]:
    """Ответ ``query_range`` -> ``[(unix-время, строка)]``."""
    return [
        (int(stamp_ns) / 1e9, str(line))
        for stream in body.get("data", {}).get("result", [])
        for stamp_ns, line in stream.get("values", [])
    ]


def parse_window(at: float, line: str) -> Optional[Window]:
    """Строка ``wheel_telemetry`` -> :class:`Window`; чужая строка - ``None``. Стоявших колёс в строке нет."""
    fields = {key: float(value) for key, value in _FIELD_RE.findall(line)}
    if "wheel_telemetry" not in line or "moving_s" not in fields:
        return None
    wheels = {
        label: {name: fields[f"{wheel}_{name}"] for name in ("i", "ipk", "sat", "dips") if f"{wheel}_{name}" in fields}
        for wheel, label in _LOG_WHEELS.items()
        if f"{wheel}_i" in fields
    }
    return Window(at, fields["moving_s"], fields.get("vbat"), wheels)


def _wheel_summary(windows: Sequence[Window], label: str) -> Optional[Dict[str, float]]:
    """Колесо за поездку: ток - среднее |тока| окон с весом секунд хода. Минус в журнале - колесо тормозило
    (в строках до vesc_nexus 2.5.1 - или ехало назад); о туго идущем колесе говорит величина."""
    rows = [(max(w.moving_s, 0.1), w.wheels[label]) for w in windows if label in w.wheels]
    if not rows:
        return None
    total = sum(weight for weight, _ in rows)
    return {
        "current_a": round(sum(weight * abs(row["i"]) for weight, row in rows) / total, 2),
        "peak_a": round(max(row.get("ipk", 0.0) for _, row in rows), 1),
        "at_limit": round(sum(weight * row.get("sat", 0.0) for weight, row in rows) / total, 2),
        "dips": int(sum(row.get("dips", 0.0) for _, row in rows)),
    }


def tight_wheel(currents: Dict[str, float]) -> Optional[Tuple[str, Optional[float]]]:
    """``(колесо, во сколько раз больше остальных)``, если ток одного колеса заметно выше; сравнение - от трёх колёс.
    Остальные почти без тока - колесо названо, отношения нет (``None``)."""
    if len(currents) < 3:
        return None
    label = max(currents, key=lambda name: currents[name])
    rest = median(value for name, value in currents.items() if name != label)
    if currents[label] - rest < TIGHT_MARGIN_A or currents[label] < TIGHT_RATIO * rest:
        return None
    return label, round(currents[label] / rest, 1) if rest > 0 else None


def _last_windows(rows: Iterable[Tuple[float, str]]) -> List[Window]:
    """Окна последней поездки, новые первыми: пауза длиннее :data:`TRIP_GAP_S` отделяет её от прежней."""
    windows = sorted((w for w in (parse_window(at, line) for at, line in rows) if w), key=lambda w: w.at, reverse=True)
    trip = windows[:1]
    for window in windows[1:]:
        if trip[-1].at - window.at > TRIP_GAP_S:
            break
        trip.append(window)
    return trip


def last_trip(rows: Iterable[Tuple[float, str]], now: float) -> Optional[Dict[str, Any]]:
    """Сводка последней поездки; ``None`` - поездок в журнале нет."""
    trip = _last_windows(rows)
    if not trip:
        return None
    summaries = {label: _wheel_summary(trip, label) for label in WHEEL_ORDER}
    wheels = {label: summary for label, summary in summaries.items() if summary}
    tight, ratio = tight_wheel({label: summary["current_a"] for label, summary in wheels.items()}) or (None, None)
    volts = [w.battery_v for w in trip if w.battery_v]
    return {
        "ended_ago_s": max(0, round(now - trip[0].at)),
        "moving_s": round(sum(w.moving_s for w in trip), 1),
        "battery_min_v": min(volts) if volts else None,
        "wheels": wheels,
        "tight": tight,
        "tight_ratio": ratio,
    }


def _duration(seconds: float) -> str:
    """«50 с», «12 мин», «2 ч 26 мин»."""
    if seconds < 90:
        return f"{round(seconds)} с"
    hours, minutes = divmod(round(seconds / 60), 60)
    return f"{hours} ч {minutes} мин" if hours else f"{minutes} мин"


def _verdict(trip: Dict[str, Any]) -> str:
    """Вывод о тугом колесе; меньше трёх колёс с током - сравнивать не с чем, вывода нет."""
    if trip["tight"]:
        how = f"в {trip['tight_ratio']} раза больше" if trip["tight_ratio"] else "заметно больше"
        return f"Тугое колесо: {WHEEL_TITLES[trip['tight']]}, ток {how}, чем у остальных."
    return "Ток ровный, тугого колеса не видно." if len(trip["wheels"]) >= 3 else ""


def trip_message(trip: Optional[Dict[str, Any]]) -> str:
    """Готовая фраза о последней поездке: только числа сводки. Робот на подставке пишет такие же строки, поэтому речь о
    колёсах, а не о том, что робот куда-то ехал."""
    if trip is None:
        return f"За последние {TRIP_LOOKBACK_H} ч в журнале нет сводок хода: похоже, колёса не крутились."
    moving, ago = _duration(trip["moving_s"]), _duration(trip["ended_ago_s"])
    battery = f", батарея не ниже {trip['battery_min_v']} В" if trip["battery_min_v"] else ""
    lines = [f"Колёса крутились {moving}, последний раз {ago} назад{battery}."]
    wheels = trip["wheels"]
    if wheels:
        currents = ", ".join(f"{WHEEL_TITLES[label]} {wheel['current_a']} А" for label, wheel in wheels.items())
        lines.append(f"Средний ток: {currents}.")
    still = [WHEEL_TITLES[label] for label in WHEEL_ORDER if label not in wheels]
    if still:
        lines.append(f"Не крутились: {', '.join(still)}.")
    lines.append(_verdict(trip))
    limited = [f"{WHEEL_TITLES[label]} {round(wheel['at_limit'] * 100)}%"
               for label, wheel in wheels.items() if wheel["at_limit"] >= AT_LIMIT_MIN]
    if limited:
        lines.append(f"У потолка регулятора (доля хода): {', '.join(limited)}.")
    return "\n".join(line for line in lines if line)
