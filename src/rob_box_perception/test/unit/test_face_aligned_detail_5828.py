"""«Деталь» выровненного кропа лица - вторая мера рядом с резкостью ворот, пока только в сводке (#5828, шаг 2а).

Ворота качества кропа решают по дисперсии лапласиана исходного кропа (``DEFAULT_MIN_SHARPNESS = 50``). Замер
15.12.2026 на 261 кропе из галереи робота (на ПК кроп испорчен затемнением с шумом, размытием и смазом; вектор
сравнён с вектором того же кропа без порчи): эта величина отличает кроп с годным вектором (сходство от 0,75) от
негодного (ниже 0,6) с площадью под ROC 0,58. Неподвижная голова перед камерой ночью 15.12 (запись ``35994eb5``,
яркость кропа 23,6): лапласиан 49..81 - ворота то пускают кадр, то нет, а робот узнаёт её со сходством 0,91-0,95.

Новая мера - меньшее собственное число тензора структуры сглаженного выровненного входа сети 112x112
(``face_embedding.aligned_detail``): площадь под ROC на том же опыте 0,90, у той же головы ночью 6,8..7,3.
Здесь она только измеряется и вместе с яркостью входа идёт в строку ``[лицо] кроп: … деталь=… яркость_входа=…``;
каким быть порогу и делить ли меру на квадрат яркости - после чисел с робота.

Слои: сама мера (нужен cv2), ``face_quality`` (число в выборке и в строке), ``FaceRecognizer`` (когда меряется).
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

embedding = importlib.import_module('rob_box_perception.face_embedding')
quality = importlib.import_module('rob_box_perception.face_quality')
face_recognition_mod = importlib.import_module('rob_box_perception.face_recognition')
FaceRecognizer = face_recognition_mod.FaceRecognizer
CropSample, CropSamples = quality.CropSample, quality.CropSamples

SIDE = 112


# ============================================================================
# 1. Мера: что она видит и чего не видит лапласиан
# ============================================================================

def _rgb(gray: Any) -> np.ndarray:
    gray = np.clip(np.rint(gray), 0, 255).astype(np.uint8)
    return np.dstack([gray, gray, gray])


def _texture() -> np.ndarray:
    """Пятнистая поверхность без выделенного направления: перепады во все стороны, как у лица."""
    cv2 = pytest.importorskip('cv2')
    noise = np.random.default_rng(5828).normal(0.0, 1.0, (SIDE, SIDE)).astype(np.float32)
    smooth = cv2.GaussianBlur(noise, (0, 0), 2.0)
    return 128.0 + 60.0 * smooth / float(smooth.std())


def _smear(gray: np.ndarray, kernel: np.ndarray) -> np.ndarray:
    cv2 = pytest.importorskip('cv2')
    return cv2.filter2D(gray, -1, kernel.astype(np.float32) / float(kernel.sum()), borderType=cv2.BORDER_REFLECT_101)


def _both(gray: Any):
    """(«деталь», резкость ворот) одного и того же входа. Без cv2 обе меры не считаются - тест пропускается."""
    pytest.importorskip('cv2')
    picture = _rgb(gray)
    return embedding.aligned_detail(picture)[0], embedding.sharpness(picture)


def test_textured_face_sized_input_has_detail():
    detail, _sharp = _both(_texture())
    assert detail > 100.0


def test_defocus_lowers_detail_but_less_than_it_lowers_the_laplacian():
    """Размытие объектива: лапласиан исходного кропа падает всемеро - и на размытии σ = 1 px, которое вектор лица не
    портит (сходство 0,97), ворота отбивают 69 % кропов. «Деталь» падает втрое: мера мягче к тому, что мягко для сети."""
    cv2 = pytest.importorskip('cv2')
    base = _texture()
    detail, sharp = _both(base)
    blurred_detail, blurred_sharp = _both(cv2.GaussianBlur(base, (0, 0), 2.0))
    assert 0.2 < blurred_detail / detail < 0.5
    assert blurred_sharp / sharp < blurred_detail / detail


@pytest.mark.parametrize('kernel', [np.ones((1, 15)), np.ones((15, 1)), np.eye(15)],
                         ids=['по горизонтали', 'по вертикали', 'по диагонали'])
def test_motion_smear_of_any_direction_lowers_detail_more_than_the_laplacian(kernel):
    """Смаз убирает перепады только вдоль движения. Лапласиан складывает все направления, и кроп со смазом 15 px
    (сходство векторов 0,62) проходит его порог в каждом шестом случае. «Деталь» - энергия самого бедного
    направления, каким бы оно ни было."""
    base = _texture()
    detail, sharp = _both(base)
    smeared_detail, smeared_sharp = _both(_smear(base, kernel))
    assert smeared_detail / detail < 0.2
    assert smeared_detail / detail < smeared_sharp / sharp


def test_stripes_have_no_detail_across_them_though_the_laplacian_is_huge():
    columns = np.tile(128.0 + 80.0 * np.sin(2 * np.pi * np.arange(SIDE) / 8.0), (SIDE, 1))
    detail, sharp = _both(columns)
    assert sharp > 1000.0 and detail < 1e-3


def test_poorest_direction_is_found_when_it_is_not_an_axis():
    """Диагональные полосы: по x и по y перепадов поровну и много, а вдоль полос их нет. Мера - собственное число
    тензора, а не меньшее из двух осевых: она должна быть много меньше осевой энергии."""
    cv2 = pytest.importorskip('cv2')
    ys, xs = np.mgrid[0:SIDE, 0:SIDE].astype(np.float32)
    picture = _rgb(128.0 + 80.0 * np.sin(2 * np.pi * (xs + ys) / 11.3))
    smooth = cv2.GaussianBlur(cv2.cvtColor(picture, cv2.COLOR_RGB2GRAY).astype(np.float32), (0, 0), 1.0)
    along_x = float(np.mean((cv2.Sobel(smooth, cv2.CV_32F, 1, 0, ksize=3) / 8.0) ** 2))
    along_y = float(np.mean((cv2.Sobel(smooth, cv2.CV_32F, 0, 1, ksize=3) / 8.0) ** 2))
    assert min(along_x, along_y) > 100.0
    assert embedding.aligned_detail(picture)[0] < 0.1 * min(along_x, along_y)


def test_detail_grows_as_the_square_of_brightness():
    """Вдвое темнее - вчетверо меньше: мера не нормирована яркостью нарочно. Тёмный кроп и для сети хуже (шум), а на
    опыте нормированная мера разделяла годные и негодные кропы хуже (площадь под ROC 0,75 против 0,90)."""
    base = _texture()
    detail, _sharp = _both(base)
    dim_detail, _dim_sharp = _both(base * 0.5)
    assert dim_detail / detail == pytest.approx(0.25, abs=0.03)


def test_sensor_noise_passes_the_laplacian_threshold_but_has_no_detail():
    """Ровная поверхность с шумом матрицы в 2 единицы: лапласиан выше порога ворот (50), «детали» нет. Так ночью
    ворота резкости и решали - по шуму, а не по фокусу."""
    noisy = 128.0 + np.random.default_rng(1).normal(0.0, 2.0, (SIDE, SIDE))
    detail, sharp = _both(noisy)
    assert sharp > face_recognition_mod.DEFAULT_MIN_SHARPNESS and detail < 0.5


def test_flat_input_has_zero_detail_and_never_a_negative_one():
    pytest.importorskip('cv2')
    assert embedding.aligned_detail(np.full((SIDE, SIDE, 3), 128, dtype=np.uint8)) == (0.0, 128.0)


def test_brightness_of_the_same_input_comes_with_the_detail():
    """Мера растёт как квадрат яркости, и делить ли её на этот квадрат, решат числа с робота: в сводку идут оба
    числа. Яркость - самого входа сети, а не кропа снимка: в кропе фон."""
    pytest.importorskip('cv2')
    base = _texture()
    _detail, mean = embedding.aligned_detail(_rgb(base))
    _dim_detail, dim_mean = embedding.aligned_detail(_rgb(base * 0.5))
    assert mean == pytest.approx(float(_rgb(base)[..., 0].mean()), abs=0.5)
    assert 100.0 < mean < 160.0 and dim_mean == pytest.approx(mean / 2.0, abs=1.0)
    half = np.full((SIDE, SIDE, 3), 40, dtype=np.uint8)
    half[:, SIDE // 2:] = 200
    assert embedding.aligned_detail(half)[1] == pytest.approx(120.0, abs=0.5)


@pytest.mark.parametrize('crop', [
    None,
    np.zeros((SIDE, SIDE), dtype=np.uint8),
    np.zeros((100, SIDE, 3), dtype=np.uint8),
    np.zeros((SIDE, 100, 3), dtype=np.uint8),
    np.zeros((342, 260, 3), dtype=np.uint8),
], ids=['нет кропа', 'серый без каналов', 'ниже', 'уже', 'прямоугольный кроп снимка'])
def test_only_the_network_input_is_measured(crop):
    """Мера определена на входе сети 112x112x3: на другом размере числа несравнимы, и их нет."""
    assert embedding.aligned_detail(crop) is None


def test_no_cv2_means_no_measure_and_no_exception(monkeypatch):
    import builtins

    real_import = builtins.__import__

    def without_cv2(name, *args, **kwargs):
        if name == 'cv2':
            raise ImportError('cv2 недоступен (тест)')
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, '__import__', without_cv2)
    assert embedding.aligned_detail(np.full((SIDE, SIDE, 3), 128, dtype=np.uint8)) is None


# ============================================================================
# 2. Выборка и строка сводки
# ============================================================================

class _Clock:
    def __init__(self) -> None:
        self.now = 1000.0

    def __call__(self) -> float:
        return self.now


OK = CropSample(None, 131.0, 182.0, 412.0, 148)
BLURRY = CropSample('blurry', 24.0, 31.0, 12.4, 342)


def test_a_sample_has_no_detail_until_it_is_measured():
    dark = CropSample('dark', 14.0, 21.0, None, 342)
    assert (OK.detail, OK.input_mean, dark.detail, dark.input_mean) == (None, None, None, None)


def test_detail_is_added_to_the_last_sample_of_its_kind_and_keeps_its_moment():
    clock = _Clock()
    samples = CropSamples(clock=clock)
    samples.note(OK)
    samples.note(BLURRY)
    clock.now += 7.0
    samples.detail('ok', (17.68, 96.2))
    view = samples.view()
    assert view['ok'] == (7.0, CropSample(None, 131.0, 182.0, 412.0, 148, 17.68, 96.2))
    assert view['blurry'] == (7.0, BLURRY), 'чужая выборка не тронута'


def test_detail_without_a_number_or_without_a_sample_changes_nothing():
    samples = CropSamples(clock=_Clock())
    samples.note(OK)
    samples.detail('ok', None)
    samples.detail('blurry', (3.3, 40.0))
    assert samples.view() == {'ok': (0.0, OK)}
    samples.detail('ok', (17.68, 96.2))
    samples.detail('ok', None)
    kept = samples.view()['ok'][1]
    assert (kept.detail, kept.input_mean) == (17.68, 96.2), 'мера, которую не удалось снять, уже снятую не стирает'


def test_a_newer_crop_starts_without_the_detail_of_the_older_one():
    samples = CropSamples(clock=_Clock())
    samples.note(OK)
    samples.detail('ok', (17.68, 96.2))
    samples.note(OK)
    assert samples.view()['ok'][1] == OK


def test_measure_detail_measures_the_aligned_input_once_and_skips_a_missing_one():
    samples = CropSamples(clock=_Clock())
    samples.note(BLURRY)
    aligned, calls = object(), []

    def measure(seen: Any) -> tuple:
        calls.append(seen)
        return 6.9, 34.0

    quality.measure_detail(samples, 'blurry', None, measure)
    assert calls == [] and samples.view()['blurry'][1].detail is None
    quality.measure_detail(samples, 'blurry', aligned, measure)
    measured = samples.view()['blurry'][1]
    assert calls == [aligned] and (measured.detail, measured.input_mean) == (6.9, 34.0)


def test_line_names_detail_and_the_brightness_of_the_input_after_sharpness():
    """Числа головы-манекена ночью 15.12: кроп снимка тёмный (24), вход сети светлее (34) - в нём нет фона."""
    view = {'ok': (1.0, CropSample(None, 24.0, 69.0, 61.4, 321, 6.95, 34.4)),
            'blurry': (2.0, CropSample('blurry', 24.0, 69.0, 49.3, 333, 6.86, 33.6))}
    assert quality.samples_line(view, 60.0) == (
        '[лицо] кроп: годный яркость=24 контраст=69 резкость=61 деталь=7.0 яркость_входа=34 сторона=321px'
        ' | отказ blurry яркость=24 контраст=69 резкость=49 деталь=6.9 яркость_входа=34 сторона=333px'
    )


def test_line_stays_as_it_was_for_a_crop_without_detail():
    assert quality.samples_line({'ok': (1.0, OK)}, 60.0) == (
        '[лицо] кроп: годный яркость=131 контраст=182 резкость=412 сторона=148px')
    logger = MagicMock()
    quality.log_samples(logger, {'blurry': (1.0, CropSample('blurry', 24.0, 31.0, 12.4, 342, 0.04, 127.6))}, 60.0)
    logger.info.assert_called_once_with(
        '[лицо] кроп: отказ blurry яркость=24 контраст=31 резкость=12 деталь=0.0 яркость_входа=128 сторона=342px')



def test_rescue_moves_the_last_rejected_sample_to_the_good_one_with_a_mark():
    """``CropSamples.rescue``: последний отбитый резкостью - теперь последний годный, тот же момент, отказа в сводке нет."""
    clock = iter([10.0, 12.0]).__next__
    samples = quality.CropSamples(clock=clock)
    samples.note(quality.CropSample('blurry', 125.0, 160.0, 43.0, 166))
    samples.rescue('blurry')
    view = samples.view()
    assert set(view) == {'ok'} and view['ok'][1].rescued and view['ok'][1].reason is None and view['ok'][0] == 2.0
    assert samples.rescued_total == 1

# ============================================================================
# 3. FaceRecognizer: когда мера считается; решение ворот от неё не зависит
# ============================================================================

LANDMARKS = [0.44, 0.44, 0.56, 0.44, 0.50, 0.52, 0.45, 0.60, 0.55, 0.60]
ALIGNED = np.full((SIDE, SIDE, 3), 90, dtype=np.uint8)


class _Embedder:
    def __init__(self) -> None:
        self.seen: List[Any] = []

    def embed(self, crops: List[Any]) -> List[Any]:
        self.seen.extend(crops)
        return [np.ones(8, dtype=np.float32) for _ in crops]


class _Store:
    def stats(self) -> dict:
        return {}

    def identify(self, embedding: Any) -> None:
        return None

    def record_encounter(self, *args: Any, **kwargs: Any) -> None:
        return None


def _frame() -> np.ndarray:
    return np.random.default_rng(7).integers(0, 255, size=(480, 640, 3), dtype=np.uint8)


def _detection(landmarks: Any = LANDMARKS) -> dict:
    return {'bbox_cx': 0.5, 'bbox_cy': 0.5, 'bbox_w': 0.3, 'bbox_h': 0.4, 'confidence': 0.9, 'landmarks': landmarks}


class _Probe:
    """Подмены модуля узнавания: что ворота «измерили», чем выровняли и что отдали мере."""

    def __init__(self, monkeypatch, mean: float, contrast: float, sharp: float, detail: Any = (6.9, 34.0),
                 align: Any = 'ok', **recognizer: Any) -> None:
        self.aligned_calls: List[Any] = []
        self.measured: List[Any] = []
        monkeypatch.setattr(face_recognition_mod, 'crop_brightness_contrast', lambda crop: (mean, contrast))
        monkeypatch.setattr(face_recognition_mod, 'sharpness', lambda crop: sharp)
        monkeypatch.setattr(face_recognition_mod, 'aligned_detail', self._measure(detail))
        monkeypatch.setattr(face_recognition_mod, 'align_face', None if align is None else self._align(align))
        self.embedder = _Embedder()
        self.recognizer = FaceRecognizer(embedder=self.embedder, store=_Store(), **recognizer)

    def _measure(self, detail: Any):
        def measure(aligned: Any) -> Any:
            self.measured.append(aligned)
            return detail

        return measure

    def _align(self, how: str):
        def align(image: Any, landmarks: Any) -> Any:
            self.aligned_calls.append(landmarks)
            if how == 'raises':
                raise ValueError('битые точки (тест)')
            return None if how == 'none' else ALIGNED

        return align

    def run(self, landmarks: Any = LANDMARKS) -> dict:
        self.recognizer.process([_detection(landmarks)], _frame(), now=0.0)
        return {key: sample for key, (_age, sample) in self.recognizer.stats()['crop_samples'].items()}


def test_good_crop_carries_the_detail_of_what_went_to_the_network(monkeypatch):
    probe = _Probe(monkeypatch, 131.0, 182.0, 412.0, detail=(17.68, 96.2))
    samples = probe.run()
    assert set(samples) == {'ok'} and (samples['ok'].detail, samples['ok'].input_mean) == (17.68, 96.2)
    assert len(probe.measured) == 1 and probe.measured[0] is ALIGNED
    assert len(probe.embedder.seen) == 1 and probe.embedder.seen[0] is ALIGNED, 'в сеть ушёл тот же кроп, что измерен'
    assert len(probe.aligned_calls) == 1, 'ради меры лицо второй раз не выравнивается'


def test_good_crop_without_face_points_has_no_detail(monkeypatch):
    """Нет точек лица - в сеть идёт прямоугольный кроп снимка (фолбек #2773): на нём мера не определена."""
    probe = _Probe(monkeypatch, 131.0, 182.0, 412.0)
    samples = probe.run(landmarks=None)
    assert samples['ok'].detail is None and probe.measured == [] and len(probe.embedder.seen) == 1


def test_good_crop_whose_alignment_failed_has_no_detail(monkeypatch):
    probe = _Probe(monkeypatch, 131.0, 182.0, 412.0, align='none')
    samples = probe.run()
    assert samples['ok'].detail is None and probe.measured == []


def test_crop_rejected_as_blurry_with_little_detail_stays_rejected_and_measured(monkeypatch):
    """Ночная сцена робота 16.12: резкость 12, «деталь» 3,4 - отказ остаётся, мера в сводке. В сеть кроп не идёт."""
    probe = _Probe(monkeypatch, 22.0, 52.0, 12.0, detail=(3.4, 27.0))
    samples = probe.run()
    assert set(samples) == {'blurry'} and (samples['blurry'].detail, samples['blurry'].input_mean) == (3.4, 27.0)
    assert probe.measured == [ALIGNED] and probe.embedder.seen == []
    stats = probe.recognizer.stats()
    assert stats['crop_rejected_by_reason']['blurry'] == 1 and stats['crop_rejected_total'] == 1


@pytest.mark.parametrize('mean,contrast,reason', [(14.0, 21.0, 'dark'), (120.0, 10.0, 'flat')])
def test_crop_rejected_before_sharpness_is_neither_aligned_nor_measured(monkeypatch, mean, contrast, reason):
    probe = _Probe(monkeypatch, mean, contrast, 999.0)
    samples = probe.run()
    assert samples[reason].detail is None and probe.aligned_calls == [] and probe.measured == []


def test_blurry_crop_without_face_points_is_not_measured(monkeypatch):
    probe = _Probe(monkeypatch, 24.0, 69.0, 12.0)
    samples = probe.run(landmarks=None)
    assert samples['blurry'].detail is None and probe.aligned_calls == [] and probe.measured == []


def test_blurry_crop_whose_face_points_are_broken_is_still_rejected_and_the_frame_survives(monkeypatch):
    probe = _Probe(monkeypatch, 24.0, 69.0, 12.0, align='raises')
    samples = probe.run()
    assert samples['blurry'].detail is None and probe.measured == []
    assert probe.recognizer.stats()['crop_rejected_by_reason']['blurry'] == 1


def test_blurry_crop_whose_alignment_gave_nothing_is_not_measured(monkeypatch):
    probe = _Probe(monkeypatch, 24.0, 69.0, 12.0, align='none')
    samples = probe.run()
    assert samples['blurry'].detail is None and probe.measured == []


def test_module_without_alignment_measures_nothing_and_works_as_before(monkeypatch):
    probe = _Probe(monkeypatch, 24.0, 69.0, 12.0, align=None)
    assert probe.run()['blurry'].detail is None and probe.measured == []
    passed = _Probe(monkeypatch, 131.0, 182.0, 412.0, align=None)
    assert passed.run()['ok'].detail is None and passed.measured == [] and len(passed.embedder.seen) == 1


def test_measure_that_could_not_be_taken_leaves_the_sample_without_detail(monkeypatch):
    """cv2 нет у меры (``None``): выборка остаётся с тремя числами ворот."""
    probe = _Probe(monkeypatch, 131.0, 182.0, 412.0, detail=None)
    assert probe.run()['ok'].detail is None and len(probe.measured) == 1


@pytest.mark.parametrize('sharp,detail,reason', [
    (60.0, 0.01, 'ok'),     # резкость выше порога: второго взгляда нет - и новых отказов нет
    (43.0, 49.4, 'ok'),     # робот 15.12 12:19Z: резкость 43 у порога, «деталь» 49,4 - годный по детали
    (40.0, 5.0, 'ok'),      # порог включительно
    (40.0, 4.99, 'blurry'),
    (12.0, 3.4, 'blurry'),  # ночная сцена 16.12: обе меры низкие
])
def test_second_look_by_detail_rescues_only_what_the_laplacian_rejected(monkeypatch, sharp, detail, reason):
    """#5828 шаг 4: кроп, отбитый одной резкостью, годный, если «деталь» выровненного входа не ниже 5; кроп,
    прошедший резкость, «деталью» не отбивается."""
    probe = _Probe(monkeypatch, 131.0, 182.0, sharp, detail=(detail, 120.0))
    samples = probe.run()
    assert set(samples) == {reason} and samples[reason].detail == detail
    assert len(probe.embedder.seen) == (1 if reason == 'ok' else 0)


def test_rescued_crop_goes_to_the_network_with_a_mark_and_a_count_not_as_a_rejection(monkeypatch):
    probe = _Probe(monkeypatch, 125.0, 160.0, 43.0, detail=(49.4, 67.0))
    samples = probe.run()
    stats = probe.recognizer.stats()
    assert samples['ok'].rescued and samples['ok'].reason is None
    assert stats['crop_rescued_by_detail'] == 1
    assert stats['crop_rejected_total'] == 0 and stats['crop_rejected_by_reason'].get('blurry', 0) == 0
    assert probe.embedder.seen == [ALIGNED]
    line = quality.samples_line(probe.recognizer.stats()['crop_samples'], 60.0)
    assert line.startswith('[лицо] кроп: годный по детали яркость=125 контраст=160 резкость=43 деталь=49.4')


def test_zero_min_detail_turns_the_second_look_off_but_still_measures(monkeypatch):
    probe = _Probe(monkeypatch, 125.0, 160.0, 43.0, detail=(49.4, 67.0), min_detail=0.0)
    samples = probe.run()
    assert set(samples) == {'blurry'} and samples['blurry'].detail == 49.4 and probe.embedder.seen == []
    assert probe.recognizer.stats()['crop_rescued_by_detail'] == 0
