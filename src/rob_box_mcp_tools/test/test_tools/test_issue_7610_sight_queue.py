"""#7610: наблюдение человека и его вид приходят врозь - очередь кадров слежения их сводит.

Контракт (``core.sight_queue``):
  1. Вид узнаётся по штампу кадра и рамке: числа в темах округлены по-разному, а чужой вид никому не достаётся.
  2. Зрение считает вид - наблюдение человека ждёт свой до ``WAIT_S``, а кадры после него - за ним: порядок не
     меняется. Не дождалось - идёт без вида.
  3. Зрение вида не считает или замолчало - никто не ждёт. Не ждут и лица, и тот, кого в этом кадре видно плохо.
"""

import struct

import pytest

from rob_box_mcp_tools.core.approach import Sighting
from rob_box_mcp_tools.core.sight_queue import ALIVE_S, WAIT_S, SightQueue
from rob_box_nav_common import people_looks
from rob_box_nav_common.people_looks import PersonLook

pytestmark = pytest.mark.unit

STAMP = 1797957123.520113
HIS, OTHERS = (640.123, 352.519, 210.777, 640.031), (300.0, 350.0, 200.0, 600.0)


@pytest.fixture
def queue():
    """Очередь, чьи часы ставит тест."""
    made = SightQueue(clock=lambda: made.now)
    made.now = 100.0
    return made


def _sighting(stamp=STAMP, box=HIS, class_name="person"):
    """Наблюдение из сообщения ROS: рамка там - float32."""
    box = struct.unpack("4f", struct.pack("4f", *box))
    return Sighting(class_name, "oak_d", stamp, "cam", box, (1280, 720))


def _looks(stamp=STAMP, **people):
    """Вид людей из сообщения темы: ``his`` и ``others`` - у кого какой."""
    boxes = {"his": HIS, "others": OTHERS}
    seen = [PersonLook(boxes[whose], numbers) for whose, numbers in people.items()]
    return people_looks.parse(people_looks.payload(stamp, seen))


def _taken(queue):
    return [(one.stamp, None if one.look is None else one.look.numbers) for one in queue.take()]


def test_everyone_gets_the_look_of_his_frame_and_his_box(queue):
    queue.put_looks(_looks(his=(1.0, 0.0), others=(0.0, 1.0)))
    queue.put_looks(_looks(STAMP + 0.2, his=(0.0, -1.0)))
    queue.put(_sighting())
    queue.put(_sighting(box=OTHERS))
    queue.put(_sighting(STAMP + 0.2))
    assert _taken(queue) == [(STAMP, (1.0, 0.0)), (STAMP, (0.0, 1.0)), (STAMP + 0.2, (0.0, -1.0))]
    assert queue.take() == []


def test_a_person_waits_for_his_look_and_the_later_frames_wait_behind_him(queue):
    queue.put_looks(_looks(STAMP - 0.5))
    queue.put(_sighting(STAMP - 0.5))
    queue.put(_sighting())
    queue.put(_sighting(STAMP + 0.1, class_name="face"))
    assert _taken(queue) == [(STAMP - 0.5, None)], "в том кадре его видно плохо - ждать нечего"
    queue.now += WAIT_S / 2.0
    assert queue.take() == []
    queue.put_looks(_looks(his=(1.0, 0.0)))
    assert _taken(queue) == [(STAMP, (1.0, 0.0)), (STAMP + 0.1, None)]


def test_the_look_did_not_come_and_the_frame_goes_without_it(queue):
    queue.put_looks(_looks(STAMP - 0.5))
    queue.put(_sighting())
    assert queue.take() == []
    queue.now += WAIT_S
    assert _taken(queue) == [(STAMP, None)]


def test_nobody_sends_looks_and_nobody_waits(queue):
    queue.put(_sighting())
    assert _taken(queue) == [(STAMP, None)]
    queue.put_looks(_looks())
    queue.now += ALIVE_S + 0.1
    queue.put(_sighting(STAMP + 9.0))
    assert _taken(queue) == [(STAMP + 9.0, None)], "считало и перестало"
