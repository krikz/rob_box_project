"""Батарея из ros2_control: напряжение из BatteryState и поля BatteryState (#4001, #4002).

Чистые функции без ROS-импортов (тестируются обычным ``pytest``): узлы
(``context_aggregator_node``, ``battery_state_node``) только достают сообщение
и публикуют результат.

Откуда напряжение. ``vesc_nexus`` отдаёт батарею в ros2_control интерфейсом
``battery/voltage`` (вольты шины, 10S Li-ion), ``battery_state_broadcaster``
(ros2_controllers 6.11) публикует его в ``sensor_msgs/BatteryState``. На Humble
напряжение доставали из ``control_msgs/DynamicJointState``, но в Lyrical
``joint_state_broadcaster`` этот топик не публикует (#2187, #6302).

Шкала и кривая. ``sensor_msgs/BatteryState.percentage`` по конвенции ROS
лежит в 0..1. Кривая «вольты -> заряд» и пороги живут в ОДНОМ месте,
``rob_box_core.battery`` (его же использует ``rob_box_mcp_tools``); здесь
только разбор сообщения, сглаживание и сборка полей.

Сглаживание. Под нагрузкой (езда) напряжение проседает на вольты, а процент
по кривой прыгает. Публикуемый процент считается от экспоненциально
сглаженного напряжения (постоянная времени ``DEFAULT_SMOOTHING_TAU_S``);
первая выборка принимается без задержки.

«Нет данных» - не «полная батарея»: нет напряжения (нет joint, ``<= 0``, NaN,
устарело) -> ``present=False`` и ``NaN`` в числовых полях.

Предупреждения (``DrainWatch``). 27.12.2026 робот простоял без провода 34 минуты и погас
молча: пороги ждали 20 %, а платы гасли при 31 %. Теперь он говорит заранее, вслух и в чат,
а за минуту до конца гасит платы сам: пропажа питания посреди записи портит карты памяти.
"""

from __future__ import annotations

import math
from typing import NamedTuple, Optional

from rob_box_core.battery import minutes_left, on_charger, valid_voltage, voltage_to_fraction

#: Через сколько секунд без свежего напряжения считаем данные устаревшими.
DEFAULT_STALE_S = 5.0

#: Постоянная времени EMA напряжения, секунды (0 - сглаживание выключено).
DEFAULT_SMOOTHING_TAU_S = 45.0

#: Как часто писать напряжение в журнал, секунды (0 - не писать). 21.12.2026 робот
#: погас стоя через 21 мин после «54 %», а ряда напряжения не было ни в журналах,
#: ни в метриках - разряд восстановить было не из чего. Строка в минуту даёт ряд в Loki.
DEFAULT_LOG_PERIOD_S = 60.0

_NAN = float('nan')


class BatteryFields(NamedTuple):
    """Что публиковать в ``sensor_msgs/BatteryState`` (NaN = неизвестно)."""

    present: bool
    voltage: float
    percentage: float


#: Нет данных: батарея не «present», числа неизвестны.
NO_BATTERY = BatteryFields(present=False, voltage=_NAN, percentage=_NAN)


def voltage_from_battery_state(present, voltage) -> Optional[float]:
    """Напряжение из полей ``sensor_msgs/BatteryState`` (``None`` - данных нет).

    Читают и ``/battery_state_broadcaster/battery_state`` (там NaN, если замера нет),
    и наш ``/battery_state`` - обратная сторона ``battery_fields``: при устаревшем
    замере издатель ставит ``present=False`` и NaN, и читатель не должен принять это
    за ноль вольт.
    """
    if not present:
        return None
    return valid_voltage(voltage)


def ema_step(previous: Optional[float], sample: float, dt_s: float, tau_s: float) -> float:
    """Один шаг EMA с постоянной времени ``tau_s`` (не зависит от частоты выборок).

    ``previous is None`` (первая выборка) или ``tau_s <= 0`` - выборка как есть,
    без задержки. ``dt_s <= 0`` (повторная выборка в тот же момент) - без изменений.
    """
    if previous is None or tau_s <= 0.0:
        return sample
    if dt_s <= 0.0:
        return previous
    alpha = 1.0 - math.exp(-dt_s / tau_s)
    return previous + alpha * (sample - previous)


class VoltageSmoother:
    """Сглаживатель напряжения: ``update(volts, now_s)`` -> сглаженные вольты."""

    def __init__(self, tau_s: float = DEFAULT_SMOOTHING_TAU_S):
        """Создать сглаживатель с постоянной времени ``tau_s`` секунд."""
        self.tau_s = float(tau_s)
        self.value: Optional[float] = None
        self._at: Optional[float] = None

    def update(self, volts: float, now_s: float) -> float:
        """Принять выборку в момент ``now_s`` и вернуть сглаженное значение."""
        dt = 0.0 if self._at is None else now_s - self._at
        self.value = ema_step(self.value, volts, dt, self.tau_s)
        self._at = now_s
        return self.value

    def reset(self) -> None:
        """Забыть историю (данные устарели): следующая выборка - без задержки."""
        self.value = None
        self._at = None


def battery_fields(volts, age_s: Optional[float], stale_s: float = DEFAULT_STALE_S,
                   smoothed=None) -> BatteryFields:
    """Поля BatteryState по последнему напряжению и его возрасту в секундах.

    ``voltage`` - последнее измеренное; ``percentage`` - от ``smoothed``
    (если передано и осмысленно), иначе от ``volts``.
    """
    volts = valid_voltage(volts)
    if volts is None or age_s is None or age_s > stale_s:
        return NO_BATTERY
    basis = valid_voltage(smoothed)
    return BatteryFields(True, volts, voltage_to_fraction(volts if basis is None else basis))


class VoltageLog:
    """Сводка напряжения для журнала: последнее, мин/макс сырых замеров за период, их число.

    ``add(volts, now_s)`` - каждый валидный замер; ``take(now_s, smoothed, fraction)`` -
    строка, когда с первого замера периода прошло ``period_s`` (копилка начинается
    заново), иначе ``None``. Без замеров строки нет: где батареи нет (сим, стенд без
    VESC), журнал не засоряется. Минимум за период - просадка под нагрузкой, сглаженное
    значение - то, от чего считается процент.
    """

    def __init__(self, period_s: float = DEFAULT_LOG_PERIOD_S):
        """Создать копилку с периодом ``period_s`` секунд (0 и меньше - не писать)."""
        self.period_s = float(period_s)
        self._clear()

    def _clear(self) -> None:
        self._since: Optional[float] = None
        self._last: Optional[float] = None
        self._low: Optional[float] = None
        self._high: Optional[float] = None
        self._count = 0

    def add(self, volts: float, now_s: float) -> None:
        """Учесть валидный замер ``volts`` в момент ``now_s``."""
        if self._since is None:
            self._since = now_s
        self._last = volts
        self._low = volts if self._low is None else min(self._low, volts)
        self._high = volts if self._high is None else max(self._high, volts)
        self._count += 1

    def take(self, now_s: float, smoothed: Optional[float] = None,
             fraction: Optional[float] = None) -> Optional[str]:
        """Строка журнала, если период прошёл (и копилка пуста заново), иначе ``None``."""
        if self.period_s <= 0.0 or self._since is None or now_s - self._since < self.period_s:
            return None
        basis = valid_voltage(smoothed)
        smooth = '?' if basis is None else f'{basis:.2f} В'
        percent = '?' if fraction is None or math.isnan(fraction) else f'{fraction * 100.0:.0f} %'
        line = (f'батарея {self._last:.2f} В (сглаженное {smooth}, {percent}); '
                f'за {now_s - self._since:.0f} с мин {self._low:.2f}, макс {self._high:.2f} В, '
                f'замеров {self._count}')
        self._clear()
        return line


#: Предупреждения: (за сколько минут до пропажи питания, какими словами). Минуты - по замеру стоящего робота
#: (``rob_box_core.battery``), в езде выйдет раньше. За двенадцать успеть дойти с проводом, за шесть - добежать.
#: Сам робот гаснет минутой раньше, чем пропадёт питание, отсюда «через пять минут» за шесть.
WARNINGS = (
    (12.0, 'Батарея садится: минут через десять я выключусь. Поставьте меня на зарядку.'),
    (6.0, 'Батарея почти пустая, через пять минут выключусь. Вставьте провод зарядки.'),
)
#: За столько минут до пропажи питания робот выключается сам: на слова и на платы уходит около минуты.
EMPTY_MINUTES = 2.0
EMPTY_WORDS = ('Батарея кончилась, через полминуты выключусь. Вставьте провод зарядки. '
               'Не успеете - потом включите меня кнопкой.')
#: Столько батарея остаётся пустой до этих слов: просадка на трогании робота не гасит.
EMPTY_HOLD_S = 15.0
#: От слов до выключения: успеть вставить провод.
EMPTY_GRACE_S = 30.0
#: Ниже - не батарея робота, а стенд или шина без неё: платы гаснут при 36,7 В.
NOT_OUR_BATTERY_V = 33.0
#: Провод вставили после предупреждения: слышно, что контакт есть.
CHARGING_AGAIN = 'Спасибо, заряжаюсь.'


class Advice(NamedTuple):
    """Что делать с разрядом сейчас: сказать ``words`` и погасить ли платы."""

    words: Optional[str] = None
    power_off: bool = False


class DrainWatch:
    """Когда сказать о батарее и когда выключиться. Каждое слово - один раз, пока робот не вернётся на зарядку."""

    def __init__(self):
        """Начать со знания «ничего ещё не сказано»."""
        self._forget()

    def _forget(self) -> None:
        self._said = math.inf  # минуты последнего сказанного предупреждения
        self._empty_since: Optional[float] = None
        self._off_at: Optional[float] = None  # когда гасить платы; просьба уже ушла - бесконечность

    def step(self, volts, smoothed, now_s: float) -> Advice:
        """Что делать сейчас: остаток - по сглаженным вольтам, провод виден сразу по сырым."""
        if on_charger(volts):
            warned = self._said < math.inf
            self._forget()
            return Advice(CHARGING_AGAIN if warned else None)
        if self._off_at is not None:  # слова сказаны: отменяет их только провод
            due = now_s >= self._off_at
            if due:
                self._off_at = math.inf
            return Advice(power_off=due)
        left = minutes_left(smoothed)
        if left is None or smoothed < NOT_OUR_BATTERY_V:
            return Advice()
        if left <= EMPTY_MINUTES:
            return self._empty(now_s)
        self._empty_since = None
        due = [warning for warning in WARNINGS if left <= warning[0] < self._said]
        if not due:
            return Advice()
        self._said, words = min(due)  # включили уже севшим - сразу последнее, а не оба подряд
        return Advice(words)

    def _empty(self, now_s: float) -> Advice:
        """Батарея пуста: продержалась ``EMPTY_HOLD_S`` - сказать и назначить выключение."""
        if self._empty_since is None:
            self._empty_since = now_s
        if now_s - self._empty_since < EMPTY_HOLD_S:
            return Advice()
        self._said, self._off_at = 0.0, now_s + EMPTY_GRACE_S
        return Advice(EMPTY_WORDS)
