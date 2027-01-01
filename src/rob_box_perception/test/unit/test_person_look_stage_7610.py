"""Вид людей на кадре детектора (#7610): считает, только пока слушают; у каждого - свой вид, своя рамка и штамп кадра.

Без ускорителя: вместо сети - средний цвет вырезки. Числа сети и пороги проверены на настоящих прохожих, см. модуль.
"""

from __future__ import annotations

import sys
import types

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("cv2")

from rob_box_nav_common import people_looks  # noqa: E402
from rob_box_perception import person_look_stage  # noqa: E402

WIDTH, HEIGHT, STAMP = 1280, 720, 1797957123.520113
RED, GREEN = (200, 10, 10), (10, 200, 10)


def person(cx, bottom, height, class_name="person"):
    """Наблюдение человека: стоит в столбце ``cx``, рамка кончается в строке ``bottom``."""
    return {
        "class_name": class_name,
        "bbox_cx_px": cx,
        "bbox_cy_px": bottom - height / 2.0,
        "bbox_w_px": height / 2.5,
        "bbox_h_px": height,
    }


def box(seen):
    return tuple(seen[side] for side in person_look_stage._BOX)


def frame(*painted):
    """Серый кадр, на котором люди - прямоугольники своего цвета."""
    rgb = np.full((HEIGHT, WIDTH, 3), 90, np.uint8)
    for seen, colour in painted:
        cx, cy, wide, high = box(seen)
        rows = slice(max(0, round(cy - high / 2)), round(cy + high / 2))
        rgb[rows, max(0, round(cx - wide / 2)) : round(cx + wide / 2)] = colour
    return types.SimpleNamespace(rgb=rgb, stamp=STAMP)


class Net:
    """Вместо сети: вид - средний цвет. Буфер ответа, как у HailoRT, один на все счёты."""

    def __init__(self):
        self.pictures, self.trouble, self._answer = [], None, np.empty((1, 1, 3), np.float32)

    def run(self, picture):
        if self.trouble is not None:
            raise self.trouble
        self.pictures.append(picture)
        self._answer[...] = picture.reshape(-1, 3).mean(axis=0)
        return [self._answer]


@pytest.fixture
def stand():
    """Счёт вида, сеть, отправленное, журнал и слушатель."""
    made = types.SimpleNamespace(net=Net(), sent=[], journal=[], listened=True)
    made.stage = person_look_stage.PersonLookStage(
        made.net,
        needed=lambda: made.listened,
        publish=lambda text: made.sent.append(people_looks.parse(text)),
        log=made.journal.append,
    )
    return made


def test_nobody_listens_nothing_is_counted(stand):
    stand.listened = False
    seen = person(300, 700, 400)
    stand.stage.look(frame((seen, RED)), [seen])
    assert stand.net.pictures == [] and stand.sent == []


def test_everyone_has_his_own_look_box_and_the_stamp_of_the_frame(stand):
    one, other = person(300, 700, 400), person(900, 650, 300)
    stand.stage.look(frame((one, RED), (other, GREEN)), [one, person(500, 300, 90, "chair"), other])
    (message,) = stand.sent
    assert message.stamp == STAMP
    assert [seen.box for seen in message.people] == [box(one), box(other)]
    assert [int(np.argmax(seen.look)) for seen in message.people] == [0, 1], "красный остался красным"


def test_an_empty_frame_is_told_too(stand):
    stand.stage.look(frame(), [])
    assert stand.sent == [people_looks.PeopleLooks(STAMP)]


def test_the_net_gets_the_person_stretched_to_its_input(stand):
    seen = person(300, 700, 400)
    stand.stage.look(frame((seen, RED)), [seen])
    (picture,) = stand.net.pictures
    assert picture.shape == (256, 128, 3) and picture.dtype == np.uint8 and picture.flags["C_CONTIGUOUS"]
    assert (picture == RED).all(), "ни полей, ни фона по бокам, цвета в том же порядке"


def test_a_person_over_the_edge_of_the_frame_is_cut_by_it():
    seen = person(20, 760, 500)
    picture = person_look_stage.cut_out(frame((seen, GREEN)).rgb, box(seen))
    assert picture.shape == (256, 128, 3) and (picture == GREEN).all()


# ---------------------------------------------------------------- кого видно


def _in_view(*people):
    return person_look_stage.in_view([box(seen) for seen in people])


def test_who_is_hidden_by_somebody_nearer_is_not_told():
    near, behind = person(600, 700, 500), person(640, 600, 350)
    assert _in_view(behind, near) == [box(near)], "виден был бы тот, кто впереди"
    beside = person(790, 600, 350)
    assert _in_view(beside, near) == [box(near), box(beside)], "заслонён краешком"


def test_when_both_have_no_feet_in_the_frame_the_larger_is_nearer():
    near, behind = person(600, 720, 700), person(620, 720, 450)
    assert _in_view(behind, near) == [box(near)]


def test_the_small_are_not_told_and_the_nearest_go_first():
    small = person(100, 400, person_look_stage.LEAST_HEIGHT_PX - 1.0)
    far, near = person(400, 500, 200), person(900, 700, 500)
    assert _in_view(small, far, near) == [box(near), box(far)]
    crowd = [person(60 + 150 * place, 500 + place, 200) for place in range(8)]
    assert _in_view(*crowd) == [box(seen) for seen in reversed(crowd)][: person_look_stage.MOST_PEOPLE]


# ---------------------------------------------------------------- неполадки и включение


def test_trouble_is_said_once_and_recovery_too(stand):
    seen = person(300, 700, 400)
    stand.net.trouble = FileNotFoundError("Нет модели /opt/rob_box/models/repvgg_a0_person_reid_512.hef")
    for _ in range(3):
        stand.stage.look(frame((seen, RED)), [seen])
    assert stand.sent == [] and len(stand.journal) == 1 and "Нет модели" in stand.journal[0]
    stand.net.trouble = None
    for _ in range(2):
        stand.stage.look(frame((seen, RED)), [seen])
    assert len(stand.sent) == 2 and len(stand.journal) == 2


def test_the_start_tells_if_the_model_works(stand):
    stand.stage.warm_up()
    assert [picture.shape for picture in stand.net.pictures] == [(256, 128, 3)] * 2
    assert len(stand.journal) == 1 and "работает: 3 чисел" in stand.journal[0]


def test_the_trouble_said_at_the_start_is_not_said_again(stand):
    stand.net.trouble = RuntimeError("ускоритель занят")
    stand.stage.warm_up()
    stand.stage.look(frame(), [person(300, 700, 400)])
    assert stand.sent == [] and stand.journal == ["[вид людей] не считается: ускоритель занят"]


def test_without_a_model_file_it_is_off():
    assert person_look_stage.attach(None, "") is None


def test_the_stage_listens_to_its_own_topic(monkeypatch):
    """Считать или нет, решает число слушателей темы, в которую узел и пишет."""
    ros = types.ModuleType("std_msgs.msg")
    ros.String = lambda data: types.SimpleNamespace(data=data)
    monkeypatch.setitem(sys.modules, "std_msgs", types.ModuleType("std_msgs"))
    monkeypatch.setitem(sys.modules, "std_msgs.msg", ros)
    monkeypatch.setattr(person_look_stage, "HefSession", lambda path: Net())
    sent, listeners = [], [0]
    topic = types.SimpleNamespace(get_subscription_count=lambda: listeners[0], publish=sent.append)
    node = types.SimpleNamespace(
        create_publisher=lambda kind, name, depth: topic if name == people_looks.TOPIC else None,
        get_logger=lambda: types.SimpleNamespace(info=lambda line: None),
    )
    stage, seen = person_look_stage.attach(node, "/models/person.hef"), person(300, 700, 400)
    stage.look(frame((seen, RED)), [seen])
    assert sent == []
    listeners[0] = 1
    stage.look(frame((seen, RED)), [seen])
    assert people_looks.parse(sent[0].data).people[0].box == box(seen)
