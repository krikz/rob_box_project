"""Ворота качества кропа лица: по каким пикселям решать, строить ли вектор, - и что они измерили, в сводку ноды.

У найденного лица два кропа. Снимок (``face_embedding.crop_face``) - прямоугольник с запасом по краям: лицо в нём
занимает меньше трети площади, остальное - фон. Вход сети (``face_embedding.align_face``) - лицо, вписанное по пяти
точкам в 112x112: по нему строится вектор, фона там почти нет.

Яркость и контраст меряются на входе сети. До 22.12.2026 они мерились на снимке, и чёрный силуэт на светлом фоне
проходил оба порога за счёт фона: запись ``db6b4334`` (#5842, 97 встреч) - снимок 32-39 при пороге 20, само лицо 4-8.
А сеть на чёрном входе отдаёт почти один и тот же вектор, кто бы ни стоял в кадре (сходство разных людей 0,85-0,92),
и такая запись узнаёт всех подряд. Точек лица нет - выравнивать нечем, в сеть идёт сам снимок, по нему и решаем.

Резкость - дисперсия лапласиана снимка. Она меряет не один фокус: растёт как квадрат яркости и падает с размером лица
в пикселях. Поэтому кроп, отбитый ею, смотрится второй раз - по «детали» входа сети (``aligned_detail``, #5828):
тусклое, но чёткое лицо годное.

Раньше ворот - :func:`unlit`: чёрное и лицо, и фон вокруг. Лица там не видно никому, это выдумка детектора, и
события о ней нет вовсе.

Что ворота увидели у последнего годного кропа и у последнего отбитого по каждой причине, идёт в сводку ноды
(``[лицо] кроп: …``): без живых чисел порог не проверить. Модуль без ROS; cv2 нет - мерить нечем, ворота открыты.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, replace
from typing import Any, Callable, Dict, Mapping, Optional, Tuple

from rob_box_perception.face_embedding import aligned_detail, crop_brightness_contrast, sharpness

#: Ключ годного кропа в выборке; ключи отказов - причины ворот (``dark`` / ``flat`` / ``blurry``).
PASSED = 'ok'
#: Порядок причин в строке сводки: годный, потом отказы в порядке ворот.
ORDER: Tuple[str, ...] = (PASSED, 'dark', 'flat', 'blurry')


@dataclass(frozen=True)
class Limits:
    """Пороги ворот, ниже - отказ: ``mean`` и ``contrast`` - яркость и контраст лица (0..255), ``sharpness`` -
    резкость снимка. ``detail`` - «деталь» входа сети, при которой кроп, отбитый резкостью, всё-таки годный; 0 -
    второго взгляда нет. Значения и откуда они - ``face_recognition.DEFAULT_MIN_*``."""

    mean: float
    contrast: float
    sharpness: float
    detail: float


@dataclass(frozen=True)
class CropSample:
    """Что ворота увидели у одного лица. ``reason`` - причина отказа или ``None`` (кроп годный); ``mean`` и
    ``contrast`` - яркость и контраст входа сети, а без точек лица (``aligned`` ложно) - снимка; ``sharpness`` и
    ``detail`` - ``None``, если до резкости дело не дошло или выравнивать было нечем; ``side_px`` - короткая сторона
    снимка (лицо с запасом); ``rescued`` - резкость кроп отбила, «деталь» оставила."""

    reason: Optional[str]
    mean: float
    contrast: float
    sharpness: Optional[float]
    side_px: int
    detail: Optional[float] = None
    aligned: bool = False
    rescued: bool = False


def judge(snapshot: Any, aligned: Optional[Any], limits: Limits) -> Optional[CropSample]:
    """Ворота качества одного лица: ``snapshot`` - снимок, ``aligned`` - вход сети (``None`` - точек лица нет, в сеть
    пойдёт снимок). Порядок: темно -> плоско -> смазано; резкость считается, только если кроп прошёл первые две.

    Returns:
        Измеренное вместе с решением; ``None`` - измерить не вышло (нет cv2): кроп тогда проходит. Без cv2
        ``sharpness`` отдаёт 0, и решение по ней отбило бы каждое лицо.
    """
    measured = crop_brightness_contrast(snapshot if aligned is None else aligned)
    if measured is None:
        return None
    mean, contrast = measured
    side = int(min(snapshot.shape[0], snapshot.shape[1]))
    sample = CropSample(None, mean, contrast, None, side, aligned=aligned is not None)
    if mean < limits.mean:
        return replace(sample, reason='dark')
    if contrast < limits.contrast:
        return replace(sample, reason='flat')

    sharp = float(sharpness(snapshot))
    detail = None if aligned is None else aligned_detail(aligned)
    sample = replace(sample, sharpness=sharp, detail=detail)
    if sharp >= limits.sharpness:
        return sample
    if detail is not None and 0.0 < limits.detail <= detail:
        return replace(sample, rescued=True)
    return replace(sample, reason='blurry')


def unlit(snapshot: Any, limits: Limits) -> bool:
    """Снимок целиком - чёрное место кадра: и темно, и плоско разом, по тем же порогам, что у входа сети.

    Ночь на 26.12.2026 (#3780): лицо робота гасло, в комнате темнело, и в силуэте предмета детектор раз в три секунды
    видел лицо - уверенность 0,60-0,77, место в кадре всегда одно. Снимок там - яркость 3, контраст 16. От двух таких
    кадров подряд робот просыпался и освещал комнату сам: спал по 1-9 минут и снова десять бодрствовал. Человек у
    светлого окна (#5842) сюда не попадает: лицо чёрное, но фон на снимке светлый."""
    measured = crop_brightness_contrast(snapshot)
    return measured is not None and measured[0] < limits.mean and measured[1] < limits.contrast


class CropSamples:
    """Последний годный кроп и последний отброшенный по каждой причине - с моментом, когда их видели."""

    def __init__(self, clock: Callable[[], float] = time.monotonic) -> None:
        self._clock = clock
        self._last: Dict[str, Tuple[float, CropSample]] = {}
        #: Сколько кропов, отбитых резкостью, оказались годными по «детали» (#5828).
        self.rescued_total = 0

    def note(self, sample: CropSample) -> None:
        self._last[sample.reason or PASSED] = (self._clock(), sample)
        if sample.rescued:
            self.rescued_total += 1

    def view(self) -> Dict[str, Tuple[float, CropSample]]:
        """Ключ (``ok`` или причина отказа) -> (сколько секунд назад, выборка)."""
        now = self._clock()
        return {key: (now - seen, sample) for key, (seen, sample) in self._last.items()}


def _words(key: str, sample: CropSample) -> str:
    """Одна выборка словами. ``яркость_входа`` и ``контраст_входа`` - лицо на входе сети, ``яркость`` и ``контраст`` -
    снимок с фоном: по ряду в Loki видно, по каким пикселям решено."""
    head = ('годный по детали' if sample.rescued else 'годный') if key == PASSED else f'отказ {key}'
    where = '_входа' if sample.aligned else ''
    sharp = '' if sample.sharpness is None else f' резкость={sample.sharpness:.0f}'
    detail = '' if sample.detail is None else f' деталь={sample.detail:.1f}'
    light = f'яркость{where}={sample.mean:.0f} контраст{where}={sample.contrast:.0f}'
    return f'{head} {light}{sharp}{detail} сторона={sample.side_px}px'


def samples_line(view: Mapping[str, Tuple[float, CropSample]], max_age_s: float) -> str:
    """Строка сводки ``[лицо] кроп: …`` из выборок не старше ``max_age_s`` (период сводки): то, что ворота видели
    за этот период. Свежих выборок нет - пустая строка: ночью без лиц сводка не растёт."""
    fresh = [_words(key, view[key][1]) for key in ORDER if key in view and view[key][0] <= max_age_s]
    return '[лицо] кроп: ' + ' | '.join(fresh) if fresh else ''


def log_samples(logger: Any, view: Mapping[str, Tuple[float, CropSample]], max_age_s: float) -> None:
    """Напечатать строку выборок, если она есть (ветвление здесь, а не в ноде: бюджет её класса)."""
    line = samples_line(view, max_age_s)
    if line:
        logger.info(line)


__all__ = ['ORDER', 'PASSED', 'CropSample', 'CropSamples', 'Limits', 'judge', 'log_samples', 'samples_line', 'unlit']
