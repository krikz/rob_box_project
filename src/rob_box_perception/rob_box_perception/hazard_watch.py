"""Беда внутри корпуса - вода, газ и жар у батареи, вставший кулер: когда и какими словами сказать людям.

Показания даёт плата датчиков (воду и газ - с прошивки 3.5), говорит и пишет хозяину мост ``perception_bridge``.
Здесь только решение, без ROS. Робот предупреждает, но сам не останавливается и питания не снимает: это решает
владелец.

Газ. Отсчёт SGP40 в чистом воздухе около 30 000; пары его снижают, по паспорту на 870 с каждым удвоением. У
каждого датчика свой ноль, и он плывёт, поэтому важна не величина, а падение от недавнего чистого воздуха. Духи и
спирт дают то же, что батарея, поэтому запах - просьба посмотреть, а тревога - только сильный газ, газ вместе с
теплом или жар. Пороги ПРИКИНУТЫ по паспорту: живого датчика ещё не было.
"""

from __future__ import annotations

from collections import deque
from enum import IntEnum
import math
from typing import Any, Deque, FrozenSet, List, NamedTuple, Optional, Tuple

#: Где стоят датчики воды: первый на разъёме «IO18» платы, второй на «IO19» (docs/architecture/wiring/harness.md).
WATER_PLACES = ('у батареи', 'сзади')
WATER_WORDS = 'Внутри меня вода. Выключите меня, откройте крышку и дайте просохнуть.'
#: Пока мокро, повторять вслух: первый раз могли не услышать.
WATER_REMIND_S = 120.0

#: Порт J3 платы: датчик температуры, прижатый к батарее.
BATTERY_CHANNEL = 2
BATTERY_HOT_C = 50.0
BATTERY_DANGER_C = 70.0
#: Сама по себе батарея греется на доли градуса в минуту. С газом хватает двух градусов, без него нужно пять, и
#: только на тёплой: робот, приехавший с мороза, тоже греется быстро.
RISE_WINDOW_S = 60.0
RISE_WITH_GAS_C = 2.0
RISE_FAST_C = 5.0
RISE_FAST_FROM_C = 40.0

#: Первую минуту нагреватель датчика газа прогревается: судить рано.
GAS_WARMUP_S = 60
#: Чистый воздух - самое высокое, что было недавно: вверх основа идёт за минуту, вниз - за полчаса.
CLEAN_AIR_UP_TAU_S = 60.0
CLEAN_AIR_DOWN_TAU_S = 1800.0
#: Падение отсчёта: паров вдевятеро больше, чем недавно, и в шестьдесят раз больше.
GAS_SMELL = 2600.0
GAS_STRONG = 5200.0

#: Столько секунд подряд держится худшее - это не случайный отсчёт. Успокаиваемся медленнее.
WORSE_HOLD_S = 5.0
CALM_HOLD_S = 60.0
#: Тревогу повторяем: вслух часто, в чат редко.
DANGER_SPEAK_S = 20.0
DANGER_WRITE_S = 300.0

FAN_NAMES = ('левый', 'правый')
#: Кулер, который то встаёт, то крутится, - одно сообщение, а не поток.
FAN_QUIET_S = 600.0


class Reading(NamedTuple):
    """Показания платы на один такт. Чего на ней нет - ``None`` или пусто."""

    water: Tuple[bool, ...] = ()
    gas_raw: Optional[int] = None
    gas_heated_s: int = 0
    battery_c: Optional[float] = None
    fans_stalled: Tuple[bool, ...] = ()


class Notice(NamedTuple):
    """Что сказать вслух и что написать хозяину; ``None`` - промолчать."""

    spoken: Optional[str] = None
    written: Optional[str] = None


def reading_of(session: Any) -> Reading:
    """Собрать показания из состояния обмена с платой (``HubSession``)."""
    hazard, temps, fans = session.hazard, session.temps, session.fans
    return Reading(
        water=() if hazard is None else hazard.water,
        gas_raw=None if hazard is None else hazard.gas_raw,
        gas_heated_s=0 if hazard is None else hazard.gas_heated_s,
        battery_c=None if temps is None else temps.temps_c[BATTERY_CHANNEL],
        fans_stalled=() if fans is None else tuple(fan.stalled for fan in fans.fans),
    )


class WaterWatch:
    """Вода на дне: сказать сразу, повторять, пока мокро, и написать, когда высохло."""

    def __init__(self) -> None:
        """Начать с сухого корпуса."""
        self._wet: FrozenSet[int] = frozenset()
        self._remind_at = math.inf

    def step(self, reading: Reading, now_s: float) -> List[Notice]:
        """Что сказать на этом такте."""
        before, self._wet = self._wet, _raised(reading.water)
        if before and not self._wet:
            return [Notice(written='💧 Внутри робота снова сухо.')]
        fresh = self._wet - before
        if fresh:
            self._remind_at = now_s + WATER_REMIND_S
            places = ' и '.join(WATER_PLACES[sensor] for sensor in sorted(fresh))
            written = f'💧 Внутри робота вода, датчик {places}. Выключить, открыть крышку, просушить.'
            return [Notice(WATER_WORDS, written)]
        if self._wet and now_s >= self._remind_at:
            self._remind_at = now_s + WATER_REMIND_S
            return [Notice(WATER_WORDS)]
        return []


class CleanAir:
    """Отсчёт датчика газа в недавнем чистом воздухе и падение от него."""

    def __init__(self) -> None:
        """Чистого воздуха ещё не нюхали."""
        self._level: Optional[float] = None
        self._at = 0.0

    def drop(self, raw: Optional[int], heated_s: int, now_s: float) -> float:
        """На сколько отсчёт ниже недавнего чистого воздуха; ноль - чисто или судить рано."""
        if raw is None or heated_s < GAS_WARMUP_S:
            self._level = None
            return 0.0
        if self._level is None:
            self._level = float(raw)
        else:
            tau_s = CLEAN_AIR_UP_TAU_S if raw > self._level else CLEAN_AIR_DOWN_TAU_S
            self._level += (raw - self._level) * (1.0 - math.exp((self._at - now_s) / tau_s))
        self._at = now_s
        return max(0.0, self._level - raw)


class Warming:
    """На сколько градусов батарея нагрелась за последнюю минуту."""

    def __init__(self) -> None:
        """Начать без истории."""
        self._history: Deque[Tuple[float, float]] = deque()

    def rise(self, battery_c: Optional[float], now_s: float) -> float:
        """Прибавка к самому холодному отсчёту за ``RISE_WINDOW_S``."""
        if battery_c is None:
            self._history.clear()
            return 0.0
        self._history.append((now_s, battery_c))
        while now_s - self._history[0][0] > RISE_WINDOW_S:
            self._history.popleft()
        return battery_c - min(value for _, value in self._history)


class Level(IntEnum):
    """Насколько плохо у батареи."""

    CALM = 0
    SMELL = 1
    HOT = 2
    DANGER = 3


LEVEL_WORDS = {
    Level.SMELL: 'Из отсека батареи чем-то пахнет. Проверьте, не греется ли она.',
    Level.HOT: 'Батарея горячая. Снимите меня с зарядки и дайте остыть.',
    Level.DANGER: 'Опасность! Батарея может загореться. Отойдите от меня и звоните сто двенадцать.',
}
LEVEL_NOTES = {
    Level.SMELL: '⚠️ У батареи появился газ или чужой запах ({facts}). Проверить, не греется ли она.',
    Level.HOT: '⚠️ Батарея горячая ({facts}). Снять с зарядки, дать остыть.',
    Level.DANGER: '🔥 ОПАСНОСТЬ: батарея может загореться ({facts}). Отвести людей, отсек не открывать, звонить 112.',
}


def judge(drop: float, battery_c: Optional[float], rise_c: float) -> Level:
    """Оценить один такт: падение отсчёта газа, температура батареи и её прибавка за минуту."""
    hot = battery_c is not None and battery_c >= BATTERY_HOT_C
    running_away = battery_c is not None and battery_c >= RISE_FAST_FROM_C and rise_c >= RISE_FAST_C
    boiling = battery_c is not None and battery_c >= BATTERY_DANGER_C
    if drop >= GAS_STRONG or boiling or running_away:
        return Level.DANGER
    if drop >= GAS_SMELL:
        return Level.DANGER if hot or rise_c >= RISE_WITH_GAS_C else Level.SMELL
    return Level.HOT if hot else Level.CALM


class BatteryWatch:
    """Газ и жар у батареи: хуже - говорим через секунды, лучше - через минуту."""

    def __init__(self) -> None:
        """Начать со спокойной батареи."""
        self._air = CleanAir()
        self._warming = Warming()
        self._level = Level.CALM
        self._worst = Level.CALM      # худшее с последнего спокойствия
        self._seen = Level.CALM       # оценка, которая сейчас выдерживается
        self._seen_since = 0.0
        self._speak_at = math.inf
        self._write_at = math.inf

    def step(self, reading: Reading, now_s: float) -> List[Notice]:
        """Что сказать на этом такте."""
        drop = self._air.drop(reading.gas_raw, reading.gas_heated_s, now_s)
        rise_c = self._warming.rise(reading.battery_c, now_s)
        facts = _facts(drop, reading.battery_c, rise_c)
        before = self._level
        self._settle(judge(drop, reading.battery_c, rise_c), now_s)
        if self._level > before:
            self._worst = max(self._worst, self._level)
            self._speak_at, self._write_at = now_s + DANGER_SPEAK_S, now_s + DANGER_WRITE_S
            return [Notice(LEVEL_WORDS[self._level], LEVEL_NOTES[self._level].format(facts=facts))]
        if self._level < before and self._level == Level.CALM:
            after = ' Не заряжать и не ездить, пока её не осмотрели.' if self._worst == Level.DANGER else ''
            self._worst = Level.CALM
            return [Notice(written=f'🔋 У батареи снова спокойно ({facts}).{after}')]
        if self._level == Level.DANGER:
            return self._insist(facts, now_s)
        return []

    def _settle(self, seen: Level, now_s: float) -> None:
        """Принять оценку, которая продержалась: худшую - быстро, лучшую - через минуту."""
        if seen != self._seen:
            # Хуже худшего - выдержку не начинаем заново: опасность не должна ждать дважды.
            if not (seen > self._seen > self._level):
                self._seen_since = now_s
            self._seen = seen
        held_s = now_s - self._seen_since
        if seen > self._level and held_s >= WORSE_HOLD_S or seen < self._level and held_s >= CALM_HOLD_S:
            self._level = seen

    def _insist(self, facts: str, now_s: float) -> List[Notice]:
        """Опасность не прошла: повторить вслух, а реже и в чат."""
        if now_s < self._speak_at:
            return []
        self._speak_at = now_s + DANGER_SPEAK_S
        written = None
        if now_s >= self._write_at:
            self._write_at = now_s + DANGER_WRITE_S
            written = LEVEL_NOTES[Level.DANGER].format(facts=facts)
        return [Notice(LEVEL_WORDS[Level.DANGER], written)]


class FanWatch:
    """Вставший кулер: треть воздуха уходит через него назад, платы греются."""

    def __init__(self) -> None:
        """Начать с крутящихся кулеров."""
        self._stalled: FrozenSet[int] = frozenset()
        self._quiet_until = -math.inf

    def step(self, reading: Reading, now_s: float) -> List[Notice]:
        """Что сказать на этом такте."""
        before, self._stalled = self._stalled, _raised(reading.fans_stalled)
        if not self._stalled - before or now_s < self._quiet_until:
            return []
        self._quiet_until = now_s + FAN_QUIET_S
        if len(self._stalled) > 1:
            words = 'Встали оба кулера. Выключите меня, пока я не перегрелся.'
        else:
            name = FAN_NAMES[next(iter(self._stalled))]
            words = f'Встал {name} кулер. Посмотрите, что попало в решётку.'
        return [Notice(words, f'🌀 {words}')]


class HazardWatch:
    """Все сторожа сразу."""

    def __init__(self) -> None:
        """Ни о чём ещё не сказано."""
        self._watches = (BatteryWatch(), WaterWatch(), FanWatch())

    def step(self, reading: Reading, now_s: float) -> List[Notice]:
        """Показания на такте - в слова; обычно их нет."""
        return [notice for watch in self._watches for notice in watch.step(reading, now_s)]


def _raised(flags: Tuple[bool, ...]) -> FrozenSet[int]:
    return frozenset(index for index, raised in enumerate(flags) if raised)


def _facts(drop: float, battery_c: Optional[float], rise_c: float) -> str:
    """Числа для чата: по ним видно, чему верить."""
    heat = 'температура неизвестна' if battery_c is None else f'{battery_c:.0f} °C, за минуту {rise_c:+.1f}'
    return f'{heat}, газ −{drop:.0f}'.replace('.', ',')
