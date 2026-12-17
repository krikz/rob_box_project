"""Темы вайба от того, что робот видит и слышит (#6099, шаг 2): уровень, а не толчок.

Шар вайба (``rob_box_dialog.vibe.VibeBall``) — для явных просьб: толчок держит минуты. Подсказки окружения толкали его
слабо, и тема была видна ~5 с (замер 17.12 в #6099): вайб «не жил». Тема — функция фактов, которые держатся: пока музыка
играет, ночь, декабрь, люди в кадре, идёт разговор, — уровень темы тянется к 1; факт ушёл — плавно к 0. Лицо показывает
тему, когда шар не держит просьбу (``face_director``). Стили — те же, что у шара (``face_vibe.STYLE_SLOTS``).

Важность фактов — одна таблица :data:`PRIORITY`: событие важнее обстановки. Смена темы — сначала гаснет прежняя
(:data:`SWITCH_S`), потом поднимается новая (:data:`RISE_S`); факта нет — спад за :data:`FALL_S`.
"""

from __future__ import annotations

import datetime as dt
import math
from typing import Dict, Optional, Tuple

#: Виды фактов по убыванию важности. Зарядки нет: у неё своя сцена лица (``outside.BatteryWatch``), она выше темы.
PRIORITY: Tuple[str, ...] = ("feedback", "music", "party", "talk", "morning", "alone", "night", "season")
#: Стиль факта; у музыки и оценки стиль свой (темп, похвала/ругань) — его даёт директор.
FACT_STYLE: Dict[str, str] = {
    "party": "rainbow",
    "talk": "heartbeat",
    "morning": "aurora",
    "alone": "plasma",
    "night": "stars",
    "season": "snow",
}
PRAISE_STYLE, BLAME_STYLE = "fire", "rain"
#: Сколько держатся факты-события после последнего подтверждения, с.
FEEDBACK_HOLD_S = 30.0
PARTY_HOLD_S = 60.0
TALK_HOLD_S = 120.0
MORNING_HOLD_S = 120.0
#: Компания — столько людей в одном кадре.
PARTY_PEOPLE = 3
#: Живой разговор — столько смен «человек ↔ робот» за :data:`TALK_WINDOW_S`.
TALK_TURNS = 3
TALK_WINDOW_S = 120.0
#: Никого — столько секунд пустого кадра (сон — позже, ``SOCIAL_SLEEP_AFTER_S``).
ALONE_AFTER_S = 300.0
#: Утро — первая встреча в эти местные часы после стольких часов без людей.
MORNING_HOURS = (5, 11)
MORNING_GAP_S = 3 * 3600.0
#: Ночь — местные часы с :data:`NIGHT_FROM_H` до :data:`NIGHT_TO_H`.
NIGHT_FROM_H, NIGHT_TO_H = 23, 5
#: Месяцы снегопада.
SNOW_MONTHS: Tuple[int, ...] = (12, 1)
#: Уровень темы тянется к цели экспонентой: подъём, спад без факта, гашение прежней темы при смене.
RISE_S, FALL_S, SWITCH_S = 8.0, 60.0, 3.0
#: Ниже этого уровня темы нет.
LEVEL_REST = 0.05
#: Факт обстановки (ночь, сезон, никого) живёт столько после последнего пересчёта: директор пересчитывает каждый кадр.
AMBIENT_TTL_S = 2.0
#: Волна (шаг 3, Шифу 17.12: «шёл по синусоиде»): фон темы дышит медленной синусоидой — период и нижняя доля уровня.
WAVE_PERIOD_S = 90.0
WAVE_FLOOR = 0.6


def wave(now: float) -> float:
    """Доля уровня фона темы в момент ``now``: от :data:`WAVE_FLOOR` до 1 и обратно за :data:`WAVE_PERIOD_S`."""
    return WAVE_FLOOR + (1.0 - WAVE_FLOOR) * (0.5 + 0.5 * math.sin(2.0 * math.pi * now / WAVE_PERIOD_S))


def is_night(local: dt.datetime) -> bool:
    return local.hour >= NIGHT_FROM_H or local.hour < NIGHT_TO_H


def is_morning(local: dt.datetime) -> bool:
    return MORNING_HOURS[0] <= local.hour < MORNING_HOURS[1]


class ThemeTrack:
    """Факты обстановки → тема и её уровень. Часы снаружи: :meth:`at` считает уровень от прошлого вызова."""

    def __init__(self) -> None:
        self._facts: Dict[str, Tuple[str, float]] = {}
        self._style = ""
        self._level = 0.0
        self._at: Optional[float] = None
        self._turns: list = []
        self._last_voice = ""

    # -- факты ------------------------------------------------------------------------------------------
    def hold(self, kind: str, style: str, now: float, seconds: float = math.inf) -> None:
        """Факт ``kind`` держит тему ``style`` ``seconds`` секунд (``inf`` — пока не снят)."""
        if kind in PRIORITY and style:
            self._facts[kind] = (style, now + seconds)

    def drop(self, kind: str) -> None:
        self._facts.pop(kind, None)

    def ambient(self, now: float, local: dt.datetime, alone: bool) -> None:
        """Обстановка — ночь, сезон, никого: пересчёт каждый кадр, факт живёт :data:`AMBIENT_TTL_S`."""
        for kind, on in (("night", is_night(local)), ("season", local.month in SNOW_MONTHS), ("alone", alone)):
            if on:
                self.hold(kind, FACT_STYLE[kind], now, AMBIENT_TTL_S)
            else:
                self.drop(kind)

    def note_people(self, count: int, now: float) -> None:
        if count >= PARTY_PEOPLE:
            self.hold("party", FACT_STYLE["party"], now, PARTY_HOLD_S)

    def note_voice(self, who: str, now: float) -> None:
        """Кто говорит — ``human`` или ``robot``. Смены говорящего за окно — живой разговор."""
        if who == self._last_voice:
            return
        self._last_voice = who
        self._turns = [t for t in self._turns if now - t <= TALK_WINDOW_S] + [now]
        if len(self._turns) >= TALK_TURNS:
            self.hold("talk", FACT_STYLE["talk"], now, TALK_HOLD_S)

    def note_arrival(self, now: float, local: dt.datetime, quiet_s: float) -> None:
        """Человек появился после ``quiet_s`` секунд без людей: утром после долгой тишины — «доброе утро»."""
        if is_morning(local) and quiet_s >= MORNING_GAP_S:
            self.hold("morning", FACT_STYLE["morning"], now, MORNING_HOLD_S)

    def note_feedback(self, praise: bool, now: float) -> None:
        self.hold("feedback", PRAISE_STYLE if praise else BLAME_STYLE, now, FEEDBACK_HOLD_S)

    # -- тема -------------------------------------------------------------------------------------------
    def target(self, now: float) -> str:
        """Стиль самого важного живого факта; фактов нет — пусто."""
        for kind in PRIORITY:
            fact = self._facts.get(kind)
            if fact is not None and now < fact[1]:
                return fact[0]
        return ""

    def at(self, now: float) -> Tuple[str, float]:
        """Тема и уровень 0..1 в момент ``now``; темы нет — ``("", 0.0)``."""
        dt_s = 0.0 if self._at is None else max(0.0, now - self._at)
        self._at = now
        goal = self.target(now)
        if goal and (goal == self._style or not self._style):
            self._style = goal
            self._level = 1.0 - (1.0 - self._level) * math.exp(-dt_s / RISE_S)
        else:
            tau = SWITCH_S if goal else FALL_S
            before = self._level
            self._level = before * math.exp(-dt_s / tau)
            if self._level <= LEVEL_REST:
                # Прежняя погасла внутри шага: остаток шага новая тема уже поднимается.
                faded_s = tau * math.log(before / LEVEL_REST) if before > LEVEL_REST else 0.0
                rising_s = max(0.0, dt_s - faded_s)
                self._style = goal
                self._level = 1.0 - math.exp(-rising_s / RISE_S) if goal else 0.0
        return (self._style, self._level) if self._level > LEVEL_REST else ("", 0.0)


__all__ = ["FACT_STYLE", "PRIORITY", "ThemeTrack", "is_morning", "is_night", "wave"]
