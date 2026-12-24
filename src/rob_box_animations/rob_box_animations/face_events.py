"""Эффекты лица по событиям (#6099, шаг 4): что робот делает сам — ставит код, смысл реплики — за моделью.

Замер 17–23.12: в 117 сценах модели импульс был трижды, черта — однажды. «Проснулся», «трек пошёл», «долго думаю»
модель не нарисует: в эти секунды она лица не задаёт. Смысл каждого значения — ``knowledge.FACE_EFFECT_WHEN``, здесь —
какое событие его зовёт. Слот, занятый сценой модели или темой обстановки, сильнее.
"""

from __future__ import annotations

import math
from dataclasses import replace
from typing import Dict, Mapping

from rob_box_dialog.knowledge import MUSIC_SCENE_MIN_S, MUSIC_SCENES

from .face.dsl import DSL_KEY
from .face.effects import PULSE_LEAD_S, PULSE_S
from .face.scene import FaceContext
from .face.states import SCENES

#: Сцена -> импульс на входе в неё (слот ``fx``).
ENTRY_FX: Mapping[str, str] = {
    "wakeup": "boot",  # проснулся: платы загораются по очереди
    **dict.fromkeys(MUSIC_SCENES, "shockwave"),  # трек пошёл или сменилась сцена музыки
    "happy": "sparkle",  # получилось
    "victory": "sparkle",
    "error": "glitch",  # не вышло
    "taped_mouth": "wipe",  # замолчал: шторка
}
#: Один и тот же импульс не чаще: поворотник и реплика поверх музыки возвращают в сцену много раз за трек.
PULSE_GAP_S = MUSIC_SCENE_MIN_S
#: Раздумье дольше этого — ожидание: за 4 с должна прозвучать половина ответов (ADR-0150 §14, A2).
LONG_THINKING_S = 4.0
#: Слоты долгого раздумья. Фон — только при обычной теме фонарей: своя тема держит свои огни.
LONG_THINKING: Mapping[str, str] = {"feat": "loading_eyes", "bg": "matrix"}


def entry_duration(scene: str) -> float:
    """Время от смены сцены до конца её входного импульса."""
    return PULSE_LEAD_S + PULSE_S[ENTRY_FX[scene]] if scene in ENTRY_FX else 0.0


class EntryPulses:
    """Импульс на смену сцены; помнит, когда какой играл."""

    def __init__(self) -> None:
        self._at: Dict[str, float] = {}

    def enter(self, scene: str, now: float) -> str:
        """Импульс входа в сцену. Пусто — у сцены его нет или он только что играл."""
        pulse = ENTRY_FX.get(scene, "")
        if not pulse or now - self._at.get(pulse, -math.inf) < PULSE_GAP_S:
            return ""
        self._at[pulse] = now
        return pulse


def dressed(scene: str, ctx: FaceContext, held_s: float, pulse: str) -> FaceContext:
    """Контекст кадра с эффектами события: сцена держится ``held_s`` секунд, ``pulse`` — её импульс входа."""
    if scene == DSL_KEY:
        return ctx
    slots = {"fx": pulse} if pulse else {}
    if held_s >= LONG_THINKING_S and SCENES[scene].group == "thinking":
        slots.update(LONG_THINKING)
        if ctx.rear_theme != "default":
            del slots["bg"]
    return replace(ctx, face={**slots, **(ctx.face or {})}) if slots else ctx
