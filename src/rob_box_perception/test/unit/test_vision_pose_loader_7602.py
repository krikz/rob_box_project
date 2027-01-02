"""Разбор ответа ``yolov8s_pose`` (#7602): из девяти таблиц — люди с точками в пикселях кадра.

Таблицы собирает сам тест, обратным ходом: ставит человека в клетку сетки и пишет в неё то, что написала бы модель.
"""

from __future__ import annotations

import numpy as np
import pytest

from rob_box_nav_common.people_pose import JOINTS
from rob_box_perception.gaze import Frame
from rob_box_perception.vision_pose_loader import GRIDS, MOST_SQUARES, ROOM, SIDE, PoseLoader, decode, squares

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
    """Ускоритель, который отвечает этими таблицами по очереди, а кончились — что людей нет."""

    def __init__(self, *answers):
        self.answers, self.pictures = [list(tables) for tables in answers], []

    def run(self, picture):
        self.pictures.append(picture)
        count = len(self.pictures)
        return self.answers[count - 1] if count <= len(self.answers) else list(nothing().values())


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


def test_far_people_are_looked_at_again_without_shrinking():
    """В целом кадре человек вдвое меньше, и точки грубые; во втором взгляде — на своём месте и точные."""
    pytest.importorskip("cv2")
    rough, fine = nothing(), nothing()
    # Кадр 1280×720 → квадрат: вдвое меньше и 140 сверху. Рамка в кадре — (700, 200)…(860, 560).
    put(rough, 40, 24, 20, 0.6, box=(350.0, 240.0, 430.0, 420.0), body=BODY * (0.5, 0.5, 1) + (200.0, 180.0, 0.0))
    left, top, who = squares([(700.0, 200.0, 860.0, 560.0)], 1280, 720)[0]
    assert who == [0] and left == 460 and top == 60
    put(fine, 20, 10, 10, 0.9, box=(240.0, 140.0, 400.0, 500.0), body=BODY)
    session = Session(rough.values(), fine.values())
    (person,) = PoseLoader(session).people(frame(1280, 720))
    assert len(session.pictures) == 2 and session.pictures[1].shape == (1, SIDE, SIDE, 3)
    assert person.box == pytest.approx((700.0, 200.0, 860.0, 560.0), abs=0.05) and person.score == pytest.approx(0.9)
    x, y, _ = person.joint("left_shoulder")
    assert (x, y) == pytest.approx((left + BODY[5][0], top + BODY[5][1]), abs=0.05)


def test_not_found_the_second_time_stays_as_it_was():
    """Во втором взгляде — никого или другой человек: остаётся то, что видно в целом кадре."""
    pytest.importorskip("cv2")
    rough, stranger = nothing(), nothing()
    put(rough, 40, 24, 20, 0.6, box=(350.0, 240.0, 430.0, 420.0), body=BODY * (0.5, 0.5, 1))
    put(stranger, 20, 2, 10, 0.9, box=(10.0, 140.0, 120.0, 500.0))
    for second in (nothing(), stranger):
        (person,) = PoseLoader(Session(rough.values(), second.values())).people(frame(1280, 720))
        assert person.box == pytest.approx((700.0, 200.0, 860.0, 560.0), abs=0.05)


def test_everyone_gets_into_a_square_whole():
    row = [(40.0 + 230 * place, 380.0 - 5 * place, 190.0 + 230 * place, 700.0) for place in range(5)]
    seen = []
    for left, top, who in squares(row, 1280, 720):
        assert 0 <= left <= 1280 - SIDE and 0 <= top <= 720 - SIDE
        for number in who:
            box = row[number]
            assert left <= box[0] and top <= box[1] and box[2] <= left + SIDE and box[3] <= top + SIDE
        seen += who
    assert sorted(seen) == [0, 1, 2, 3, 4]


def test_who_is_near_and_a_small_frame_need_no_second_look():
    near = (300.0, 20.0, 800.0, 20.0 + SIDE - 2 * ROOM + 1)
    assert squares([near], 1280, 720) == []
    assert squares([(10.0, 10.0, 60.0, 200.0)], 640, 360) == []
    assert squares([], 1280, 720) == []


def test_a_crowd_does_not_take_the_whole_accelerator():
    crowd = [(20.0 + 700 * place, 100.0, 120.0 + 700 * place, 400.0) for place in range(6)]
    crowd += [(1500.0, 100.0, 1600.0, 400.0)]
    chosen = squares(crowd, 4400, 720)
    assert len(chosen) == MOST_SQUARES and max(len(who) for _, _, who in chosen) == 2
    assert len(chosen[0][2]) == 2  # сначала туда, где людей больше
