"""Разбор ответа ``yolov8s_pose`` (#7602): из девяти таблиц — люди с точками в пикселях кадра.

Таблицы собирает сам тест, обратным ходом: ставит человека в клетку сетки и пишет в неё то, что написала бы модель.
"""

from __future__ import annotations

import numpy as np
import pytest

from rob_box_perception.gaze import Frame
from rob_box_perception.people_pose import JOINTS
from rob_box_perception.vision_pose_loader import GRIDS, SIDE, PoseLoader, decode

BODY = np.array([(300.0 + 7 * place, 120.0 + 20 * place, 0.5 + 0.02 * place) for place in range(len(JOINTS))])
BOX = (280.0, 100.0, 440.0, 460.0)


def nothing():
    """Пустая комната: людей нет, а рамки и точки — что попало, как и у модели."""
    noise = np.random.default_rng(7602)
    tables = {}
    for cells in GRIDS:
        tables[cells, 1] = np.full((cells, cells, 1), 0.01, np.float32)
        tables[cells, 64] = noise.normal(size=(cells, cells, 64)).astype(np.float32)
        tables[cells, 51] = noise.normal(size=(cells, cells, 51)).astype(np.float32)
    return tables


def put(tables, cells, column, row, score, box=BOX, body=BODY):
    """Человек, которого заметила клетка ``column, row`` сетки ``cells``."""
    cell = SIDE / cells
    middle_x, middle_y = (column + 0.5) * cell, (row + 0.5) * cell
    sides = np.array([middle_x - box[0], middle_y - box[1], box[2] - middle_x, box[3] - middle_y]) / cell
    weights = np.full((4, 16), 1e-9)
    for side, distance in enumerate(sides):
        whole = int(distance)
        weights[side, whole], weights[side, whole + 1] = 1 - (distance - whole), max(distance - whole, 1e-9)
    points = body.copy()
    points[:, :2] = (body[:, :2] / cell - (column, row)) / 2
    points[:, 2] = np.log(body[:, 2] / (1 - body[:, 2]))
    tables[cells, 1][row, column] = score
    tables[cells, 64][row, column] = np.log(weights).ravel()
    tables[cells, 51][row, column] = points.ravel()


class Session:
    """Ускоритель, который на любой кадр отвечает этими таблицами."""

    def __init__(self, tables):
        self.tables, self.pictures = tables, []

    def run(self, picture):
        self.pictures.append(picture)
        return self.tables


def frame(width, height):
    return Frame(
        rgb=np.zeros((height, width, 3), np.uint8),
        scale=1.0,
        pad_left=0,
        pad_top=0,
        original_w=width,
        original_h=height,
        frame_id="camera",
        stamp=1.0,
        source_name="oak_d",
    )


@pytest.mark.parametrize(("cells", "column", "row"), [(20, 11, 8), (40, 22, 17)])
def test_a_person_is_read_from_his_cell(cells, column, row):
    tables = nothing()
    put(tables, cells, column, row, 0.83)
    boxes, scores, points = decode(tables.values(), least=0.35)
    assert scores == pytest.approx([0.83])
    assert boxes[0] == pytest.approx(BOX, abs=0.01)
    assert points[0] == pytest.approx(BODY, abs=0.01)


def test_neighbour_cells_see_one_person():
    """Человека видят сразу несколько клеток и сеток: остаётся самая уверенная."""
    tables = nothing()
    put(tables, 20, 11, 8, 0.7)
    put(tables, 20, 11, 9, 0.9)
    put(tables, 40, 22, 17, 0.8)
    _, scores, _ = decode(tables.values(), least=0.35)
    assert scores == pytest.approx([0.9])


def test_two_people_side_by_side_stay_two():
    tables = nothing()
    put(tables, 20, 11, 8, 0.7)
    put(tables, 20, 14, 8, 0.9, box=(360.0, 100.0, 520.0, 460.0), body=BODY + (80.0, 0.0, 0.0))
    boxes, scores, _ = decode(tables.values(), least=0.35)
    assert scores == pytest.approx([0.9, 0.7])
    assert boxes[:, 0] == pytest.approx([360.0, 280.0], abs=0.01)


def test_an_unsure_cell_is_nobody():
    tables = nothing()
    put(tables, 20, 11, 8, 0.34)
    boxes, scores, points = decode(tables.values(), least=0.35)
    assert boxes.shape == (0, 4) and scores.shape == (0,) and points.shape == (0, 17, 3)


def test_order_of_outputs_and_a_batch_axis_do_not_matter():
    tables = nothing()
    put(tables, 20, 11, 8, 0.83)
    shuffled = [table[None] for table in reversed(list(tables.values()))]
    assert decode(shuffled, least=0.35)[1] == pytest.approx([0.83])


def test_another_model_is_refused_by_its_shapes():
    """Подложили не тот файл — узнаём сразу, а не по странным позам."""
    tables = nothing()
    del tables[40, 51]
    with pytest.raises(ValueError, match="не выходы yolov8s_pose"):
        decode(tables.values(), least=0.35)


def test_points_come_back_to_the_camera_frame():
    """Кадр 1280×720 ложится в квадрат вдвое меньше, с полями по 140 сверху и снизу. Наружу — пиксели кадра."""
    pytest.importorskip("cv2")
    tables = nothing()
    put(tables, 20, 11, 8, 0.83, box=(280.0, 180.0, 440.0, 460.0))
    session = Session(tables.values())
    (person,) = PoseLoader(session).people(frame(1280, 720))
    assert session.pictures[0].shape == (1, SIDE, SIDE, 3) and session.pictures[0].dtype == np.uint8
    assert person.box == pytest.approx((560.0, 80.0, 880.0, 640.0), abs=0.05)
    x, y, seen = person.joint("left_shoulder")
    assert (x, y) == pytest.approx((2 * BODY[5][0], 2 * (BODY[5][1] - 140)), abs=0.05)
    assert seen == pytest.approx(BODY[5][2], abs=0.001)


def test_nobody_is_an_empty_answer():
    pytest.importorskip("cv2")
    assert PoseLoader(Session(nothing().values())).people(frame(1280, 720)) == ()
