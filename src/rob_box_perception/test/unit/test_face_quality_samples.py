"""Что ворота качества кропа лица ИЗМЕРИЛИ - в сводке ноды, а не только счётчик отказов.

Порог резкости ворот (``DEFAULT_MIN_SHARPNESS = 50``) подобран без живых чисел, а резкость по дисперсии лапласиана
растёт как квадрат яркости кропа. Робот, ночь 14.12.2026 (сводка ``[лицо]`` из Loki, отбраковано кропов в час):

    час UTC   dark   blurry
    00-04     3178-3902   3099-3501
    05        1754   4428            <- светает: тот же кадр стал ярче порога яркости
    06        1561   5577               и отбит уже «резкостью»
    07          38    271

Какими были яркость и резкость этих кропов, из журнала узнать было нельзя: счётчик называл только причину. Теперь
третья строка сводки - ``[лицо] кроп: годный яркость=… контраст=… резкость=… сторона=…px | отказ blurry …`` - то, что
ворота видели за период. Решение ворот не меняется.

Слои: ``face_quality`` (чистый модуль) и ``FaceRecognizer.stats()``; сама строка ноды -
``test_vision_face_log_stats.py`` (ему нужен ``std_msgs``).
"""

from __future__ import annotations

import importlib
import sys
from pathlib import Path
from typing import Any, List
from unittest.mock import MagicMock

import numpy as np
import pytest

_HERE = Path(__file__).resolve()
_PKG_ROOT = _HERE.parents[2]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

quality = importlib.import_module('rob_box_perception.face_quality')
face_recognition_mod = importlib.import_module('rob_box_perception.face_recognition')
FaceRecognizer = face_recognition_mod.FaceRecognizer
CropSample, CropSamples = quality.CropSample, quality.CropSamples

MIN_MEAN, MIN_CONTRAST, MIN_SHARP = 20.0, 25.0, 50.0


def _crop(height: int = 342, width: int = 260) -> np.ndarray:
    return np.zeros((height, width, 3), dtype=np.uint8)


def _judge(mean: float, contrast: float, sharp: float, crop: Any = None, calls: List[Any] = None):
    def measure(seen: Any) -> float:
        if calls is not None:
            calls.append(seen)
        return sharp

    return quality.judge(_crop() if crop is None else crop, mean, contrast, MIN_MEAN, MIN_CONTRAST, MIN_SHARP, measure)


# ============================================================================
# 1. Ворота: те же проверки в том же порядке, и числа вместе с причиной
# ============================================================================

def test_dark_crop_is_rejected_before_its_sharpness_is_measured():
    calls: List[Any] = []
    sample = _judge(14.0, 21.0, 999.0, calls=calls)
    assert sample == CropSample('dark', 14.0, 21.0, None, 260)
    assert calls == [], 'ночью кроп отбит яркостью - лапласиан по нему не считается'


def test_flat_crop_is_rejected_before_its_sharpness_is_measured():
    calls: List[Any] = []
    sample = _judge(120.0, 10.0, 999.0, calls=calls)
    assert sample == CropSample('flat', 120.0, 10.0, None, 260) and calls == []


def test_dark_wins_over_flat_as_before():
    assert _judge(5.0, 5.0, 0.0).reason == 'dark'


def test_blurry_crop_carries_the_sharpness_the_gate_saw():
    assert _judge(24.0, 31.0, 12.4) == CropSample('blurry', 24.0, 31.0, 12.4, 260)


def test_good_crop_carries_all_three_numbers_and_no_reason():
    calls: List[Any] = []
    crop = _crop(148, 190)
    sample = _judge(131.0, 182.0, 412.0, crop=crop, calls=calls)
    assert sample == CropSample(None, 131.0, 182.0, 412.0, 148)
    assert len(calls) == 1 and calls[0] is crop, 'резкость считается по тому же кропу, один раз'


@pytest.mark.parametrize('mean,contrast,sharp', [(20.0, 182.0, 412.0), (131.0, 25.0, 412.0), (131.0, 182.0, 50.0)])
def test_value_on_the_threshold_passes_as_before(mean, contrast, sharp):
    """Ворота были строгими (``<``): ровно порог - кроп годный."""
    assert _judge(mean, contrast, sharp).reason is None


def test_side_is_the_short_side_of_the_crop():
    assert _judge(131.0, 182.0, 412.0, crop=_crop(90, 300)).side_px == 90
    assert _judge(131.0, 182.0, 412.0, crop=_crop(300, 90)).side_px == 90


# ============================================================================
# 2. Выборка: последний годный и последний отказ по каждой причине, с возрастом
# ============================================================================

class _Clock:
    def __init__(self) -> None:
        self.now = 1000.0

    def __call__(self) -> float:
        return self.now


OK = CropSample(None, 131.0, 182.0, 412.0, 148)
DARK = CropSample('dark', 14.0, 21.0, None, 342)
FLAT = CropSample('flat', 240.0, 3.0, None, 120)
BLURRY = CropSample('blurry', 24.0, 31.0, 12.4, 342)


def test_samples_keep_the_last_crop_of_each_kind_with_its_age():
    clock = _Clock()
    samples = CropSamples(clock=clock)
    assert samples.view() == {}
    samples.note(DARK)
    clock.now += 10.0
    samples.note(OK)
    samples.note(BLURRY)
    clock.now += 5.0
    assert samples.view() == {'dark': (15.0, DARK), 'ok': (5.0, OK), 'blurry': (5.0, BLURRY)}


def test_a_newer_crop_of_the_same_kind_replaces_the_older_one():
    clock = _Clock()
    samples = CropSamples(clock=clock)
    samples.note(BLURRY)
    clock.now += 30.0
    later = CropSample('blurry', 60.0, 80.0, 44.0, 150)
    samples.note(later)
    assert samples.view() == {'blurry': (0.0, later)}


def test_the_view_is_a_copy_the_reader_cannot_spoil():
    samples = CropSamples(clock=_Clock())
    samples.note(OK)
    samples.view().clear()
    assert set(samples.view()) == {'ok'}


# ============================================================================
# 3. Строка сводки
# ============================================================================

def test_line_names_the_good_crop_first_and_the_rejects_in_the_order_of_the_gates():
    view = {'blurry': (3.0, BLURRY), 'dark': (40.0, DARK), 'ok': (1.0, OK), 'flat': (59.0, FLAT)}
    assert quality.samples_line(view, 60.0) == (
        '[лицо] кроп: годный яркость=131 контраст=182 резкость=412 сторона=148px'
        ' | отказ dark яркость=14 контраст=21 сторона=342px'
        ' | отказ flat яркость=240 контраст=3 сторона=120px'
        ' | отказ blurry яркость=24 контраст=31 резкость=12 сторона=342px'
    )


def test_line_leaves_out_what_the_gates_saw_before_this_period():
    view = {'ok': (61.0, OK), 'blurry': (60.0, BLURRY)}
    assert quality.samples_line(view, 60.0) == (
        '[лицо] кроп: отказ blurry яркость=24 контраст=31 резкость=12 сторона=342px')


def test_no_fresh_crops_means_no_line_at_all():
    """Ночью без лиц сводка не растёт: строки нет, а не «кроп:» без чисел."""
    assert quality.samples_line({}, 60.0) == ''
    assert quality.samples_line({'ok': (3600.0, OK)}, 60.0) == ''


def test_line_is_logged_once_or_not_at_all():
    logger = MagicMock()
    quality.log_samples(logger, {'ok': (1.0, OK)}, 60.0)
    logger.info.assert_called_once_with('[лицо] кроп: годный яркость=131 контраст=182 резкость=412 сторона=148px')
    silent = MagicMock()
    quality.log_samples(silent, {'ok': (3600.0, OK)}, 60.0)
    silent.info.assert_not_called()


# ============================================================================
# 4. FaceRecognizer: ворота решают как раньше, а stats() несёт измеренное
# ============================================================================

class _Embedder:
    def __init__(self) -> None:
        self.calls = 0

    def embed(self, crops: List[Any]) -> List[Any]:
        self.calls += len(crops)
        return [np.ones(8, dtype=np.float32) for _ in crops]


class _Store:
    def stats(self) -> dict:
        return {}

    def identify(self, embedding: Any) -> None:
        return None

    def record_encounter(self, *args: Any, **kwargs: Any) -> None:
        return None


def _frame() -> np.ndarray:
    rng = np.random.default_rng(7)
    return rng.integers(0, 255, size=(480, 640, 3), dtype=np.uint8)


def _detection() -> dict:
    return {'bbox_cx': 0.5, 'bbox_cy': 0.5, 'bbox_w': 0.3, 'bbox_h': 0.4, 'confidence': 0.9, 'landmarks': None}


def _recognizer_after_one_frame(monkeypatch, mean: float, contrast: float, sharp: float):
    monkeypatch.setattr(face_recognition_mod, 'crop_brightness_contrast', lambda crop: (mean, contrast))
    monkeypatch.setattr(face_recognition_mod, 'sharpness', lambda crop: sharp)
    embedder = _Embedder()
    recognizer = FaceRecognizer(embedder=embedder, store=_Store())
    recognizer.process([_detection()], _frame(), now=0.0)
    return recognizer, embedder


@pytest.mark.parametrize('mean,contrast,sharp,reason,seen_sharp', [
    (14.0, 21.0, 999.0, 'dark', None),
    (120.0, 10.0, 999.0, 'flat', None),
    (24.0, 31.0, 12.0, 'blurry', 12.0),
])
def test_rejected_crop_is_counted_as_before_and_its_numbers_are_in_the_stats(monkeypatch, mean, contrast, sharp,
                                                                             reason, seen_sharp):
    recognizer, embedder = _recognizer_after_one_frame(monkeypatch, mean, contrast, sharp)
    stats = recognizer.stats()
    assert embedder.calls == 0 and stats['crop_rejected_by_reason'][reason] == 1
    assert set(stats['crop_samples']) == {reason}
    age, sample = stats['crop_samples'][reason]
    assert (sample.reason, sample.mean, sample.contrast, sample.sharpness) == (reason, mean, contrast, seen_sharp)
    assert sample.side_px > 0 and 0.0 <= age < 5.0


def test_good_crop_reaches_the_embedder_and_its_numbers_are_in_the_stats(monkeypatch):
    recognizer, embedder = _recognizer_after_one_frame(monkeypatch, 131.0, 182.0, 412.0)
    stats = recognizer.stats()
    assert embedder.calls == 1 and stats['crop_rejected_total'] == 0
    [(key, (_age, sample))] = stats['crop_samples'].items()
    assert key == 'ok' and (sample.mean, sample.contrast, sample.sharpness) == (131.0, 182.0, 412.0)


def test_gates_that_could_not_measure_leave_no_sample(monkeypatch):
    """cv2 нет (``crop_brightness_contrast`` -> ``None``): ворота открыты, как раньше, и мерить нечего."""
    monkeypatch.setattr(face_recognition_mod, 'crop_brightness_contrast', lambda crop: None)
    monkeypatch.setattr(face_recognition_mod, 'sharpness', lambda crop: 0.0)
    embedder = _Embedder()
    recognizer = FaceRecognizer(embedder=embedder, store=_Store())
    recognizer.process([_detection()], _frame(), now=0.0)
    assert embedder.calls == 1 and recognizer.stats()['crop_samples'] == {}


def test_thresholds_of_the_recognizer_are_the_ones_the_gates_use(monkeypatch):
    """Мутация: пороги не перепутаны местами - кроп, годный при своих порогах, отбит чужими."""
    monkeypatch.setattr(face_recognition_mod, 'crop_brightness_contrast', lambda crop: (30.0, 40.0))
    monkeypatch.setattr(face_recognition_mod, 'sharpness', lambda crop: 60.0)

    def reason(**thresholds: float):
        recognizer = FaceRecognizer(embedder=_Embedder(), store=_Store(), **thresholds)
        recognizer.process([_detection()], _frame(), now=0.0)
        return next(iter(recognizer.stats()['crop_samples']))

    assert reason() == 'ok'
    assert reason(min_crop_mean=35.0) == 'dark'
    assert reason(min_crop_contrast=45.0) == 'flat'
    assert reason(min_sharpness=65.0) == 'blurry'
