"""Поза людей моделью ``yolov8s_pose`` на Hailo-8: кадр → рамки и семнадцать точек тела (#7602).

Файл Hailo отдаёт девять сырых таблиц — по три на сетку 80×80, 40×40 и 20×20 клеток:

* 1 число на клетку — «здесь человек», уже 0…1: сигмоиду считает чип (``yolov8s_pose.alls`` модельного архива Hailo,
  ``change_output_activation``);
* 64 — рамка: от середины клетки до четырёх сторон, каждая — распределением по 16 делениям длиной в клетку;
* 51 — точки: сдвиг от угла клетки по x и y в половинах клетки и уверенность, до сигмоиды.

Где какая таблица, видно по размеру: порядок выходов у HailoRT свой.

Разбор сверен с собранной моделью (``yolov8s_pose.onnx`` из того же архива) на снимках: точки и рамки те же. На самом
чипе не запускали (31.12.2026).
"""

from __future__ import annotations

from typing import Any, Dict, Iterable, List, Tuple

from rob_box_perception.gaze import Frame
from rob_box_perception.hef_session import HefSession
from rob_box_perception.people_pose import JOINTS, Person
from rob_box_perception.vision_hailo_loader import _nms_per_class

#: Сторона квадратного входа модели.
SIDE = 640
#: Клеток на стороне у трёх сеток.
GRIDS = (80, 40, 20)
_BINS = 16
_SCORE, _BOX, _POINTS = 1, 4 * _BINS, 3 * len(JOINTS)

#: С какой уверенности это человек. Со стенда 31.12.2026: трое в симуляторе не пропадали и в глубоком приседе.
DEFAULT_LEAST = 0.35
#: Две рамки накрывают друг друга сильнее — это один человек. Стоящих рядом с таким порогом не слепляет.
OVERLAP = 0.6


class PoseLoader:
    """Кадр шва «Взгляд» → люди с точками в пикселях этого кадра."""

    def __init__(self, session: HefSession, least: float = DEFAULT_LEAST) -> None:
        self._session = session
        self._least = least

    def people(self, frame: Frame) -> Tuple[Person, ...]:
        """Люди в кадре, самый уверенный первым; никого — пусто. Ускоритель не посчитал — исключение."""
        square = frame.as_letterbox(SIDE, SIDE)
        boxes, scores, points = decode(self._session.run(square), self._least)
        # Обратно из квадрата в кадр: снять поля и масштаб.
        margin = (frame.pad_left, frame.pad_top)
        boxes = (boxes - (margin * 2)) / frame.scale
        points[..., :2] = (points[..., :2] - margin) / frame.scale
        return tuple(
            Person(score=float(score), box=tuple(box), points=tuple(map(tuple, body)))
            for score, box, body in zip(scores, boxes.tolist(), points.tolist())
        )


def decode(tables: Iterable[Any], least: float) -> Tuple[Any, Any, Any]:
    """Девять таблиц → рамки (N, 4), уверенности (N) и точки (N, 17, 3) в пикселях квадрата, лучшие первыми."""
    import numpy as np  # noqa: PLC0415 - модуль импортируется и там, где numpy нет

    boxes: List[Any] = [np.empty((0, 4))]
    scores: List[Any] = [np.empty(0)]
    points: List[Any] = [np.empty((0, len(JOINTS), 3))]
    for cells, grid in _by_grid(tables).items():
        cell = SIDE / cells
        rows, columns = np.nonzero(grid[_SCORE][..., 0] >= least)
        corner = np.stack([columns, rows], axis=1).astype(float)
        middle = corner + 0.5
        sides = _expected(grid[_BOX][rows, columns].reshape(-1, 4, _BINS))
        boxes.append(np.concatenate([middle - sides[:, :2], middle + sides[:, 2:]], axis=1) * cell)
        scores.append(grid[_SCORE][rows, columns, 0])
        body = grid[_POINTS][rows, columns].reshape(-1, len(JOINTS), 3).astype(float)
        body[..., :2] = (body[..., :2] * 2.0 + corner[:, None]) * cell
        body[..., 2] = 1.0 / (1.0 + np.exp(-body[..., 2]))
        points.append(body)
    all_boxes, all_scores, all_points = (np.concatenate(parts) for parts in (boxes, scores, points))
    kept = _nms_per_class(all_boxes, all_scores, np.zeros(len(all_boxes), dtype=int), iou_threshold=OVERLAP)
    return all_boxes[kept], all_scores[kept], all_points[kept]


def _by_grid(tables: Iterable[Any]) -> Dict[int, Dict[int, Any]]:
    """Таблицы по сеткам: ``{клеток на стороне: {чисел на клетку: таблица}}``. Не те таблицы — ``ValueError``."""
    import numpy as np  # noqa: PLC0415

    found: Dict[int, Dict[int, Any]] = {}
    shapes = []
    for table in tables:
        table = np.asarray(table)
        if table.ndim == 4:
            table = table[0]
        shapes.append(table.shape)
        found.setdefault(table.shape[0], {})[table.shape[-1]] = table
    wanted = {(cells, cells, numbers) for cells in GRIDS for numbers in (_SCORE, _BOX, _POINTS)}
    if set(shapes) != wanted or len(shapes) != len(wanted):
        raise ValueError(f"это не выходы yolov8s_pose: {sorted(shapes)}")
    return found


def _expected(weights: Any) -> Any:
    """Распределение по делениям → расстояние в клетках: среднее, взвешенное по softmax."""
    import numpy as np  # noqa: PLC0415

    share = np.exp(weights - weights.max(axis=-1, keepdims=True))
    return (share / share.sum(axis=-1, keepdims=True)) @ np.arange(_BINS)
