"""Вайб лица как длительное состояние (#3780 B): стиль шара → слоты уже существующих черт.

Шар (``rob_box_dialog.vibe.VibeBall``) катится от фактов. Пока он не у нейтрали, лицо показывает
модуляцию слотов DSL — аксессуар, палитру, темп и фон. Числа кривой живут в ``knowledge``.

Одна таблица, одно место. Стиль вне таблицы — не вайб: лицо остаётся обычным (нет выдуманного).
Явная просьба про аксессуар («надень» / «сними») — структурный вход, не разбор текста ответа.
Анимация вайбом (#6099, «гипножабу на постоянку») — слот сцены ``vibe``: шар держит саму анимацию
(``knowledge.VIBE_ANIMATIONS``), лицо крутит её фоном, пока шар не вернётся к нейтрали; ``off`` — снять.
"""

from __future__ import annotations

from typing import Mapping, Optional, Tuple

from rob_box_dialog import knowledge as kn
from rob_box_dialog.vibe import NEUTRAL, Vibe

#: Длительный стиль никогда не перезапускает разовые импульсы.
VIBE_FACE_SLOTS: Tuple[str, ...] = ("eyes", "tint", "tempo", "bg")
#: Аксессуар держится, пока шар у его стиля и не едет домой. Сняли — слот уходит сразу.
ACCESSORY = "eyes"
#: Явная просьба — сильный толчок. Музыка, человек, реплика, похвала — подсказка, не сцена.
ASK = 1.0
#: Слот сцены лица, которым просят анимацию вайбом: имя из ``knowledge.VIBE_ANIMATIONS`` или ``knowledge.VIBE_OFF``.
VIBE_SLOT = "vibe"

#: Стиль шара → слоты лица. Значения — только из ``FACE_SCENE_SLOTS``.
#: Очки — единственный аксессуар слота ``eyes``. Остальное — палитра и темп уже рисуемых черт:
#: разогрев тёплый и быстрый, думает холодный и медленный, сбой холодный и быстрый,
#: пробуждение тёплое, засыпание медленное, праздник — радужная палитра черт и фон.
STYLE_SLOTS: Mapping[str, Mapping[str, str]] = {
    "shades": {"eyes": "shades"},
    "fire": {"tint": "warm", "tempo": "fast", "bg": "fire"},
    "matrix": {"tint": "cold", "tempo": "slow", "bg": "matrix"},
    "glitch": {"tint": "cold", "tempo": "fast"},
    "boot": {"tint": "warm"},
    "power_down": {"tempo": "slow"},
    "rainbow": {"tint": "rainbow", "bg": "rainbow"},
    "plasma": {"tint": "purple", "tempo": "slow", "bg": "plasma"},
    "rain": {"tint": "blue", "tempo": "slow", "bg": "rain"},
    "slash": {"tempo": "fast"},
    # Темы обстановки (#6099, шаг 2, ``face_theme``): эффекты пачки 16.12 под чертами.
    "snow": {"tint": "cold", "tempo": "slow", "bg": "snow"},
    "stars": {"tint": "blue", "tempo": "slow", "bg": "stars"},
    "aurora": {"tint": "warm", "bg": "aurora"},
    "heartbeat": {"tint": "warm", "bg": "heartbeat"},
}


def slots_of(style: Optional[str]) -> Mapping[str, str]:
    """Слоты стиля. Чужой стиль и нейтраль — пусто, лицо не выдумывает вайб."""
    return STYLE_SLOTS.get((style or "").strip().lower(), {})


def worn(vibe: Vibe) -> Mapping[str, str]:
    """Что лицо носит сейчас. Нейтраль и путь домой — ничего.

    Стиль на снимке после толчка «neutral» ещё тот, что снимают (``previous`` — он же):
    аксессуар с такого снимка не носится. Пока шар едет к стилю или просто держит его —
    слоты таблицы.
    """
    return slots_of(_held(vibe))


def _held(vibe: Vibe) -> str:
    """Стиль, который шар держит сейчас; нейтраль и путь домой после «сними» / «off» — пусто."""
    if vibe.neutral() or vibe.style == NEUTRAL:
        return ""
    if vibe.speed < 0.0 and vibe.previous == vibe.style:
        return ""
    return vibe.style


def held_animation(vibe: Vibe) -> Optional[str]:
    """Анимация, которую лицо крутит вайбом сейчас (``knowledge.VIBE_ANIMATIONS``); иначе ``None``."""
    style = _held(vibe)
    return style if style in kn.VIBE_ANIMATIONS else None


def animation_of(slots: Mapping[str, str], holding: bool = False) -> Optional[str]:
    """Анимация явной просьбы «на постоянку»: имя из ``VIBE_ANIMATIONS`` — держать; ``off`` — снять, и только если уже
    держит (``NEUTRAL``). Нет слота или чужое значение — не просьба (``None``)."""
    if VIBE_SLOT not in slots:
        return None
    kind = str(slots.get(VIBE_SLOT) or "").strip().lower()
    if kind in kn.VIBE_ANIMATIONS:
        return kind
    if holding and kind == kn.VIBE_OFF:
        return NEUTRAL
    return None


#: Глаза, которые носят, а не просто открывают. Сейчас в слоте ``eyes`` такой один — очки.
WORN_EYES = frozenset(style for style, slots in STYLE_SLOTS.items() if slots.get(ACCESSORY))


def accessory_of(slots: Mapping[str, str], wearing: bool = False) -> Optional[str]:
    """Аксессуар явной просьбы. ``shades`` — надеть; «open» и пусто — снять, и только если уже надето.

    Обычные глаза (``wide``, ``squint``, ``open`` без очков) и чужой слот — не просьба (``None``):
    шар от этого не толкается, сцена LLM держит их свои 30 с.
    """
    if ACCESSORY not in slots:
        return None
    kind = str(slots.get(ACCESSORY) or "").strip().lower()
    if kind in WORN_EYES:
        return kind
    if wearing and kind in ("", "open"):
        return NEUTRAL
    return None


__all__ = [
    "ACCESSORY",
    "ASK",
    "STYLE_SLOTS",
    "VIBE_FACE_SLOTS",
    "VIBE_SLOT",
    "accessory_of",
    "animation_of",
    "held_animation",
    "slots_of",
    "worn",
]
