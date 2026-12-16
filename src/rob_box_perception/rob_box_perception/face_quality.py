"""Измеренные яркость, контраст и резкость кропа лица - в сводку ноды.

Ворота качества кропа (``FaceRecognizer._pixel_quality_reject_reason``) считают три числа и до сих пор отдавали
наружу только причину отказа и счётчик. Пороги при этом подобраны без живых чисел: ``DEFAULT_MIN_SHARPNESS = 50`` -
«на порядок ниже нормировки скоринга», сам комментарий говорит «на точность не претендует». А резкость по дисперсии
лапласиана - не свойство одного фокуса: она растёт как квадрат яркости кропа и падает с размером лица в пикселях.
Робот, ночь 14.12.2026 (сводка ``[лицо]`` из Loki, по часам): 00-04Z - ``dark`` 3,2-3,9 тыс. и ``blurry`` 3,1-3,5 тыс.
кропов в час; 05-06Z, светает - ``dark`` 1,8 и 1,6 тыс., ``blurry`` 4,4 и 5,6 тыс.: тот же кадр стал ярче порога
яркости и отбит уже «резкостью». Какая у него резкость на самом деле, из журнала узнать было нельзя.

Здесь - измерение: что получили ворота у последнего годного кропа и у последнего отброшенного по каждой причине.
Решают ворота в ``FaceRecognizer``; кроп, отбитый резкостью и прошедший второй взгляд по «детали» (#5828 шаг 4,
``face_recognition._second_look``), здесь - последний годный с отметкой (:meth:`CropSamples.rescue`). Модуль без
ROS и без cv2: резкость считает тот, кто зовёт.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, replace
from typing import Any, Callable, Dict, Mapping, Optional, Tuple

#: Ключ годного кропа в выборке; ключи отказов - причины ворот (``dark`` / ``flat`` / ``blurry``).
PASSED = 'ok'
#: Порядок причин в строке сводки: годный, потом отказы в порядке ворот.
ORDER: Tuple[str, ...] = (PASSED, 'dark', 'flat', 'blurry')


@dataclass(frozen=True)
class CropSample:
    """Что увидели ворота качества у одного кропа: ``reason`` - причина отказа или ``None`` (кроп годный);
    ``sharpness`` - ``None``, если до резкости дело не дошло (кроп отбит по яркости или контрасту раньше);
    ``side_px`` - короткая сторона кропа (лицо с запасом ``crop_margin`` по краям); ``detail`` и ``input_mean`` -
    «деталь» выровненного входа сети и его средняя яркость (``face_embedding.aligned_detail``), ``None`` - не
    мерили: выравнивания не было (нет точек лица) или кроп отбит раньше резкости. Ворота по ним не решают."""

    reason: Optional[str]
    mean: float
    contrast: float
    sharpness: Optional[float]
    side_px: int
    detail: Optional[float] = None
    input_mean: Optional[float] = None
    #: Кроп отбит резкостью, но прошёл второй взгляд по «детали» выровненного входа (#5828 шаг 4).
    rescued: bool = False


def judge(crop: Any, mean: float, contrast: float, min_mean: float, min_contrast: float, min_sharpness: float,
          measure: Callable[[Any], float]) -> CropSample:
    """Ворота качества кропа по измеренным яркости и контрасту: те же три проверки в том же порядке, что были в
    ``FaceRecognizer`` (темно -> плоско -> смазано); резкость (``measure``) считается, только если кроп прошёл первые
    две. Вместе с причиной возвращаются сами числа."""
    side = int(min(crop.shape[0], crop.shape[1]))
    if mean < min_mean:
        return CropSample('dark', mean, contrast, None, side)
    if contrast < min_contrast:
        return CropSample('flat', mean, contrast, None, side)
    sharp = float(measure(crop))
    return CropSample('blurry' if sharp < min_sharpness else None, mean, contrast, sharp, side)


class CropSamples:
    """Последний годный кроп и последний отброшенный по каждой причине - с моментом, когда их видели."""

    def __init__(self, clock: Callable[[], float] = time.monotonic) -> None:
        self._clock = clock
        self._last: Dict[str, Tuple[float, CropSample]] = {}
        #: Сколько кропов, отбитых резкостью, прошли второй взгляд по «детали» (#5828 шаг 4).
        self.rescued_total = 0

    def note(self, sample: CropSample) -> None:
        self._last[sample.reason or PASSED] = (self._clock(), sample)

    def detail(self, key: str, measured: Optional[Tuple[float, float]]) -> None:
        """«Деталь» выровненного кропа и яркость входа - последней выборке ``key``: их знают после выравнивания,
        позже ворот. Момент выборки не меняется. Меры нет (``None``) или выборки такого вида нет - ничего не
        делает."""
        last = self._last.get(key)
        if last is not None and measured is not None:
            self._last[key] = (last[0], replace(last[1], detail=float(measured[0]), input_mean=float(measured[1])))

    def rescue(self, key: str) -> None:
        """Последний кроп отказа ``key`` прошёл второй взгляд: он теперь последний годный (с отметкой ``rescued``,
        тот же момент), отказа этого вида в сводке больше нет; счётчик + 1."""
        self.rescued_total += 1
        last = self._last.pop(key, None)
        if last is not None:
            self._last[PASSED] = (last[0], replace(last[1], reason=None, rescued=True))

    def view(self) -> Dict[str, Tuple[float, CropSample]]:
        """Ключ (``ok`` или причина отказа) -> (сколько секунд назад, выборка)."""
        now = self._clock()
        return {key: (now - seen, sample) for key, (seen, sample) in self._last.items()}


def measure_detail(samples: CropSamples, key: str, aligned: Any,
                   measure: Callable[[Any], Optional[Tuple[float, float]]]) -> None:
    """«Деталь» выровненного кропа и яркость входа (``measure`` - ``face_embedding.aligned_detail``) - в выборку
    ``key``. ``aligned`` - ``None``, если выравнивания не было: мерить нечего."""
    if aligned is not None:
        samples.detail(key, measure(aligned))


def _words(key: str, sample: CropSample) -> str:
    head = ('годный по детали' if sample.rescued else 'годный') if key == PASSED else f'отказ {key}'
    sharp = '' if sample.sharpness is None else f' резкость={sample.sharpness:.0f}'
    detail = '' if sample.detail is None else f' деталь={sample.detail:.1f} яркость_входа={sample.input_mean:.0f}'
    return f'{head} яркость={sample.mean:.0f} контраст={sample.contrast:.0f}{sharp}{detail} сторона={sample.side_px}px'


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


__all__ = ['ORDER', 'PASSED', 'CropSample', 'CropSamples', 'judge', 'log_samples', 'measure_detail', 'samples_line']
