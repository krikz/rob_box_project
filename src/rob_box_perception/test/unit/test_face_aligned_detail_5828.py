"""«Деталь» выровненного кропа лица - вторая мера рядом с резкостью ворот (#5828).

Ворота резкости меряют дисперсию лапласиана снимка. Замер 15.12.2026 на 261 кропе из галереи робота (на ПК кроп
испорчен затемнением с шумом, размытием и смазом; вектор сравнён с вектором того же кропа без порчи): эта величина
отличает кроп с годным вектором (сходство от 0,75) от негодного (ниже 0,6) с площадью под ROC 0,58. Неподвижная
голова перед камерой ночью 15.12 (запись ``35994eb5``, яркость снимка 23,6): лапласиан 49..81 - ворота то пускали
кадр, то нет, а робот узнавал её со сходством 0,91-0,95.

«Деталь» - меньшее собственное число тензора структуры сглаженного входа сети 112x112
(``face_embedding.aligned_detail``): площадь под ROC на том же опыте 0,90, у той же головы ночью 6,8..7,3.

Здесь - сама мера: что она видит и чего не видит лапласиан (нужен cv2). Как ею решают ворота -
``test_face_quality.py``.
"""

from __future__ import annotations

import importlib
import sys
from pathlib import Path
from typing import Any

import numpy as np
import pytest

_HERE = Path(__file__).resolve()
_PKG_ROOT = _HERE.parents[2]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

embedding = importlib.import_module('rob_box_perception.face_embedding')
face_recognition_mod = importlib.import_module('rob_box_perception.face_recognition')

SIDE = 112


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
    return embedding.aligned_detail(picture), embedding.sharpness(picture)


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
    assert embedding.aligned_detail(picture) < 0.1 * min(along_x, along_y)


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
    assert embedding.aligned_detail(np.full((SIDE, SIDE, 3), 128, dtype=np.uint8)) == 0.0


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
