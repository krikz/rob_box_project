"""Ворота качества кропа лица (``face_quality``): по каким пикселям решают, в каком порядке и что печатают.

У лица два кропа: снимок (``crop_face``, прямоугольник с фоном) и вход сети (``align_face``, лицо 112x112). Яркость и
контраст меряются на входе сети. Раньше их мерили на снимке, и чёрный силуэт у светлого окна проходил за счёт фона:
запись ``db6b4334`` (#5842) - снимок 32-39 при пороге 20, само лицо 4-8, 97 встреч. Резкость меряется на снимке, а
кроп, отбитый ею, смотрится второй раз - по «детали» входа сети (#5828).

Раньше ворот стоит ``unlit``: снимок чёрный вместе с фоном - лица там нет, и события тоже (#3780).

Слои: ``judge`` на настоящих пикселях (нужен cv2); порядок и пороги на подменённых мерах; выборки и строка сводки;
``FaceRecognizer`` - в сеть уходит то, что измерено. Сама «деталь» - ``test_face_aligned_detail_5828.py``; строка в
журнале ноды - ``test_vision_face_log_stats.py`` (ему нужен ``std_msgs``); фолбек без точек лица -
``test_face_recognition.py``.
"""

from __future__ import annotations

import importlib
import sys
from pathlib import Path
from typing import Any, List, Optional, Tuple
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
CropSample, CropSamples, Limits = quality.CropSample, quality.CropSamples, quality.Limits


# ============================================================================
# 1. По каким пикселям решают: настоящие кропы одного кадра
# ============================================================================

FRAME_SIZE = (480, 640)
BBOX = (0.5, 0.5, 0.3, 0.4)
#: При этих точках вход сети накрывает на кадре около 246x246 px, снимок с запасом - 345x345 px.
LANDMARKS = [0.44, 0.44, 0.56, 0.44, 0.50, 0.52, 0.45, 0.60, 0.55, 0.60]
#: Лицо на кадре: ровно столько, чтобы вход сети фона не видел.
FACE = (slice(92, 350), slice(191, 449))
#: Проверяется свет: ворота резкости открыты.
LIGHT_ONLY = Limits(mean=20.0, contrast=25.0, sharpness=0.0, detail=0.0)


def _chequer(low: int, high: int) -> np.ndarray:
    """Клетки 8x8 px двух яркостей во весь кадр: контраст ``high - low``, средняя - посередине."""
    rows, columns = np.indices(FRAME_SIZE) // 8
    return np.where((rows + columns) % 2, high, low).astype(np.uint8)[..., None]


def _frame(background: Any, face: Any) -> np.ndarray:
    """Кадр: фон и лицо на нём, каждое - одна яркость или клетки ``_chequer``."""
    frame = np.empty((*FRAME_SIZE, 3), dtype=np.uint8)
    frame[:] = background
    frame[FACE] = np.broadcast_to(face, (*FRAME_SIZE, 1))[FACE]
    return frame


def _crops(frame: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    pytest.importorskip('cv2')
    margin = face_recognition_mod.DEFAULT_CROP_MARGIN
    return embedding.crop_face(frame, BBOX, margin=margin), embedding.align_face(frame, LANDMARKS)


def test_the_network_input_of_this_frame_is_all_face_and_half_of_the_snapshot_is_not():
    """Контроль сцены: без него тест ниже мог бы пройти и при мере по снимку."""
    snapshot, aligned = _crops(_frame(0, 255))
    assert aligned.min() == 255
    assert 0.4 < float((snapshot == 255).mean()) < 0.6


@pytest.mark.parametrize('background,face,reason', [
    (200, _chequer(0, 12), 'dark'),
    (0, _chequer(10, 50), None),
    (_chequer(40, 220), 120, 'flat'),
], ids=['чёрный силуэт у светлого окна', 'освещённое лицо в тёмной комнате', 'ровное пятно на пёстром фоне'])
def test_light_is_judged_on_the_face_and_not_on_the_background(background, face, reason):
    """Во всех трёх сценах снимок с фоном дал бы обратное решение - по нему и решают, если точек лица нет."""
    snapshot, aligned = _crops(_frame(background, face))
    assert quality.judge(snapshot, aligned, LIGHT_ONLY).reason == reason
    assert quality.judge(snapshot, None, LIGHT_ONLY).reason != reason


@pytest.mark.parametrize('background,face,unlit', [
    (_chequer(0, 14), 0, True),
    (200, _chequer(0, 12), False),
    (0, _chequer(10, 50), False),
    (_chequer(0, 60), 0, False),
], ids=['силуэт предмета в тёмной комнате', 'чёрный силуэт у светлого окна', 'лицо в свете экрана робота',
        'за чёрным лицом что-то видно'])
def test_a_black_spot_is_not_a_face_and_a_silhouette_against_the_light_is(background, face, unlit):
    """Мутация: мерить без фона - пропал бы человек у окна; хватило бы одной яркости - пропало бы лицо в полумраке."""
    snapshot, _aligned = _crops(_frame(background, face))
    assert quality.unlit(snapshot, LIGHT_ONLY) is unlit


# ============================================================================
# 2. Порядок ворот и пороги: меры подменены, видно, что по какому кропу меряли
# ============================================================================

SNAPSHOT = np.zeros((190, 148, 3), dtype=np.uint8)
ALIGNED = np.zeros((112, 112, 3), dtype=np.uint8)
LIMITS = Limits(mean=20.0, contrast=25.0, sharpness=50.0, detail=5.0)


@pytest.fixture
def measures(monkeypatch):
    """Поставить ``judge`` готовые числа; возвращает список «что: по какому кропу» в порядке замеров."""

    def install(light: Optional[Tuple[float, float]] = (131.0, 182.0), sharp: float = 412.0,
                detail: Optional[float] = 17.7) -> List[str]:
        seen: List[str] = []

        def fake(what: str, value: Any):
            def measure(crop: Any) -> Any:
                seen.append(f'{what}: {"вход сети" if crop.shape[:2] == (112, 112) else "снимок"}')
                return value

            return measure

        monkeypatch.setattr(quality, 'crop_brightness_contrast', fake('свет', light))
        monkeypatch.setattr(quality, 'sharpness', fake('резкость', sharp))
        monkeypatch.setattr(quality, 'aligned_detail', fake('деталь', detail))
        return seen

    return install


def test_good_crop_carries_every_number_and_each_is_taken_once_from_its_own_crop(measures):
    seen = measures()
    sample = quality.judge(SNAPSHOT, ALIGNED, LIMITS)
    assert sample == CropSample(None, 131.0, 182.0, 412.0, 148, detail=17.7, aligned=True)
    assert seen == ['свет: вход сети', 'резкость: снимок', 'деталь: вход сети']


def test_without_face_points_the_snapshot_is_measured_and_there_is_no_second_look(measures):
    seen = measures(sharp=12.0, detail=99.0)
    assert quality.judge(SNAPSHOT, None, LIMITS) == CropSample('blurry', 131.0, 182.0, 12.0, 148)
    assert seen == ['свет: снимок', 'резкость: снимок']


@pytest.mark.parametrize('light,reason', [((14.0, 21.0), 'dark'), ((120.0, 10.0), 'flat'), ((5.0, 5.0), 'dark')])
def test_dark_and_flat_are_rejected_before_sharpness_is_measured(measures, light, reason):
    """Ночью так отбито большинство кропов: лапласиан и «деталь» по ним не считаются."""
    seen = measures(light=light)
    assert quality.judge(SNAPSHOT, ALIGNED, LIMITS) == CropSample(reason, *light, None, 148, aligned=True)
    assert seen == ['свет: вход сети']


@pytest.mark.parametrize('light,sharp', [((20.0, 182.0), 412.0), ((131.0, 25.0), 412.0), ((131.0, 182.0), 50.0)])
def test_value_on_the_threshold_passes(measures, light, sharp):
    measures(light=light, sharp=sharp, detail=0.0)
    assert quality.judge(SNAPSHOT, ALIGNED, LIMITS).reason is None


@pytest.mark.parametrize('sharp,detail,min_detail,reason,rescued', [
    (60.0, 0.01, 5.0, None, False),      # резкость прошла: новых отказов «деталь» не даёт
    (43.0, 49.4, 5.0, None, True),       # робот 15.12 12:19Z: резкость у порога, лицо чёткое
    (40.0, 5.0, 5.0, None, True),        # порог включительно
    (40.0, 4.99, 5.0, 'blurry', False),
    (12.0, 3.4, 5.0, 'blurry', False),   # ночная сцена робота 16.12: обе меры низкие
    (43.0, None, 5.0, 'blurry', False),
    (43.0, 49.4, 0.0, 'blurry', False),  # 0 - второго взгляда нет, но мера в сводке остаётся
])
def test_second_look_keeps_only_what_sharpness_rejected(measures, sharp, detail, min_detail, reason, rescued):
    measures(sharp=sharp, detail=detail)
    sample = quality.judge(SNAPSHOT, ALIGNED, Limits(20.0, 25.0, 50.0, min_detail))
    assert (sample.reason, sample.rescued, sample.detail) == (reason, rescued, detail)


def test_no_cv2_means_no_decision_at_all(measures):
    """Без cv2 ``sharpness`` отдаёт 0: реши ворота по ней - и робот не узнал бы никого."""
    seen = measures(light=None, sharp=0.0)
    assert quality.judge(SNAPSHOT, ALIGNED, LIMITS) is None
    assert seen == ['свет: вход сети']


def test_side_is_the_short_side_of_the_snapshot(measures):
    measures()
    assert quality.judge(np.zeros((90, 300, 3), dtype=np.uint8), ALIGNED, LIMITS).side_px == 90


# ============================================================================
# 3. Выборки и строка сводки
# ============================================================================

class _Clock:
    def __init__(self) -> None:
        self.now = 1000.0

    def __call__(self) -> float:
        return self.now


OK = CropSample(None, 131.0, 182.0, 412.0, 148, detail=17.68, aligned=True)
RESCUED = CropSample(None, 67.0, 160.0, 43.0, 166, detail=49.4, aligned=True, rescued=True)
DARK = CropSample('dark', 14.0, 21.0, None, 342, aligned=True)
FLAT = CropSample('flat', 240.0, 3.0, None, 120)
BLURRY = CropSample('blurry', 24.0, 31.0, 12.4, 342)


def test_samples_keep_the_last_crop_of_each_kind_with_its_age():
    clock = _Clock()
    samples = CropSamples(clock=clock)
    assert samples.view() == {}
    samples.note(DARK)
    samples.note(BLURRY)
    clock.now += 10.0
    samples.note(OK)
    later = CropSample('blurry', 60.0, 80.0, 44.0, 150)
    samples.note(later)
    clock.now += 5.0
    assert samples.view() == {'dark': (15.0, DARK), 'ok': (5.0, OK), 'blurry': (5.0, later)}


def test_a_crop_kept_by_the_second_look_is_a_good_one_and_is_counted():
    samples = CropSamples(clock=_Clock())
    samples.note(OK)
    samples.note(RESCUED)
    assert samples.view() == {'ok': (0.0, RESCUED)} and samples.rescued_total == 1


def test_the_view_is_a_copy_the_reader_cannot_spoil():
    samples = CropSamples(clock=_Clock())
    samples.note(OK)
    samples.view().clear()
    assert set(samples.view()) == {'ok'}


def test_line_names_the_good_crop_first_and_the_rejects_in_the_order_of_the_gates():
    """``_входа`` - число взято со входа сети; без хвоста - со снимка (точек лица не было)."""
    view = {'blurry': (3.0, BLURRY), 'dark': (40.0, DARK), 'ok': (1.0, OK), 'flat': (59.0, FLAT)}
    assert quality.samples_line(view, 60.0) == (
        '[лицо] кроп: годный яркость_входа=131 контраст_входа=182 резкость=412 деталь=17.7 сторона=148px'
        ' | отказ dark яркость_входа=14 контраст_входа=21 сторона=342px'
        ' | отказ flat яркость=240 контраст=3 сторона=120px'
        ' | отказ blurry яркость=24 контраст=31 резкость=12 сторона=342px'
    )


def test_line_tells_a_crop_kept_by_the_second_look():
    assert quality.samples_line({'ok': (1.0, RESCUED)}, 60.0) == (
        '[лицо] кроп: годный по детали яркость_входа=67 контраст_входа=160 резкость=43 деталь=49.4 сторона=166px')


def test_line_leaves_out_what_the_gates_saw_before_this_period():
    view = {'ok': (61.0, OK), 'blurry': (60.0, BLURRY)}
    assert quality.samples_line(view, 60.0) == (
        '[лицо] кроп: отказ blurry яркость=24 контраст=31 резкость=12 сторона=342px')


def test_no_fresh_crops_means_no_line_at_all():
    """Ночью без лиц сводка не растёт: строки нет, а не «кроп:» без чисел."""
    logger = MagicMock()
    quality.log_samples(logger, {}, 60.0)
    quality.log_samples(logger, {'ok': (3600.0, OK)}, 60.0)
    logger.info.assert_not_called()
    quality.log_samples(logger, {'blurry': (1.0, BLURRY)}, 60.0)
    logger.info.assert_called_once_with(
        '[лицо] кроп: отказ blurry яркость=24 контраст=31 резкость=12 сторона=342px')


# ============================================================================
# 4. FaceRecognizer: в сеть уходит то, что измерено
# ============================================================================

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


def _face(landmarks: Any = LANDMARKS) -> dict:
    return dict(zip(('bbox_cx', 'bbox_cy', 'bbox_w', 'bbox_h'), BBOX), confidence=0.9, landmarks=landmarks)


def _recognize(frame: np.ndarray, landmarks: Any = LANDMARKS, **thresholds: float) -> Tuple[dict, List[Any]]:
    """Один кадр с одним лицом через настоящий ``FaceRecognizer``: его ``stats()`` и что дошло до сети."""
    embedder = _Embedder()
    recognizer = FaceRecognizer(embedder=embedder, store=_Store(), **thresholds)
    recognizer.process([_face(landmarks)], frame, now=0.0)
    return recognizer.stats(), embedder.seen


@pytest.fixture
def aligned_calls(monkeypatch) -> List[Any]:
    """``align_face`` узнавания отдаёт ``ALIGNED``; список - точки, с которыми её звали."""
    calls: List[Any] = []

    def align(image: Any, landmarks: Any) -> np.ndarray:
        calls.append(landmarks)
        return ALIGNED

    monkeypatch.setattr(face_recognition_mod, 'align_face', align)
    return calls


def test_silhouette_by_the_window_never_reaches_the_network():
    """#5842 целиком, без подмен: снимок светлый (около 98), лицо чёрное - записи с чужим вектором не будет."""
    pytest.importorskip('cv2')
    stats, seen = _recognize(_frame(200, _chequer(0, 12)))
    assert seen == [] and stats['crop_rejected_by_reason']['dark'] == 1
    _age, sample = stats['crop_samples']['dark']
    assert sample.aligned and sample.mean < 12.0


@pytest.mark.parametrize('embedder', [_Embedder(), None], ids=['узнаём', 'узнавание выключено'])
def test_a_face_in_the_black_is_not_told_to_anyone(embedder):
    """#3780 целиком: события нет - робот не просыпается; трека нет - Встреча не наступит, сколько бы кадров ни шло."""
    pytest.importorskip('cv2')
    recognizer = FaceRecognizer(embedder=embedder, store=_Store())
    black = _frame(_chequer(0, 14), 0)
    assert [recognizer.process([_face()], black, now=0.5 * tick) for tick in range(20)] == [[]] * 20
    stats = recognizer.stats()
    assert stats['crop_rejected_by_reason']['unlit'] == stats['crop_rejected_total'] == 20
    assert stats['encounters_total'] == 0 and stats['crop_samples'] == {}
    silhouette = _face()
    assert recognizer.process([silhouette], _frame(200, _chequer(0, 12)), now=11.0) == [silhouette]


def test_the_network_gets_the_very_crop_the_gates_measured(measures, aligned_calls):
    measured = measures()
    stats, seen = _recognize(_frame(200, 120))
    assert len(seen) == 1 and seen[0] is ALIGNED
    assert measured == ['свет: снимок', 'свет: вход сети', 'резкость: снимок', 'деталь: вход сети']
    assert aligned_calls == [LANDMARKS], 'ради ворот лицо второй раз не выравнивается'
    assert stats['crop_rejected_total'] == 0 and stats['align_used_total'] == 1
    assert set(stats['crop_samples']) == {'ok'}


def test_rejected_crop_is_counted_by_its_reason_and_not_as_one_the_network_got(measures, aligned_calls):
    measures(sharp=12.0, detail=3.4)
    stats, seen = _recognize(_frame(200, 120))
    assert seen == [] and stats['crop_rejected_total'] == 1 and stats['crop_rejected_by_reason']['blurry'] == 1
    assert (stats['align_used_total'], stats['align_fallback_total']) == (0, 0)
    age, sample = stats['crop_samples']['blurry']
    assert 0.0 <= age < 5.0 and (sample.sharpness, sample.detail) == (12.0, 3.4)


def test_crop_kept_by_the_second_look_goes_to_the_network_and_is_not_a_rejection(measures, aligned_calls):
    measures(sharp=43.0, detail=49.4)
    stats, seen = _recognize(_frame(200, 120))
    assert len(seen) == 1 and stats['crop_rescued_by_detail'] == 1
    assert stats['crop_rejected_total'] == 0 and stats['crop_samples']['ok'][1].rescued


def test_gates_that_could_not_measure_let_the_crop_through_and_leave_no_sample(measures, aligned_calls):
    measures(light=None, sharp=0.0)
    stats, seen = _recognize(_frame(200, 120))
    assert len(seen) == 1 and stats['crop_samples'] == {} and stats['crop_rejected_total'] == 0


@pytest.mark.parametrize('thresholds,key', [
    ({}, 'ok'),
    ({'min_crop_mean': 35.0}, 'dark'),
    ({'min_crop_contrast': 45.0}, 'flat'),
    ({'min_sharpness': 65.0}, 'blurry'),
    ({'min_sharpness': 65.0, 'min_detail': 2.0}, 'ok'),
])
def test_each_parameter_of_the_recognizer_is_the_threshold_of_its_own_gate(measures, aligned_calls, thresholds, key):
    """Мутация: перепутанные местами пороги дали бы у этого кропа другую причину."""
    measures(light=(30.0, 40.0), sharp=60.0, detail=3.0)
    stats, _seen = _recognize(_frame(200, 120), **thresholds)
    assert set(stats['crop_samples']) == {key}
