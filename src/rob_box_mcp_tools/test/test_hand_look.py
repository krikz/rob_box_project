"""Смотреть на людей, пока дело ждёт поднятой руки (``hand_look``, #7602): позу считает ускоритель, и только пока её слушают.

Поза - палочки: кисть выше макушки или нет; правило проверяет ``rob_box_nav_common/test/test_hand_up.py``."""

import sys
import types

import pytest

from rob_box_mcp_tools.hand_look import FRESH_S, HandLook
from rob_box_nav_common import hand_up, people_pose

LENS = people_pose.Camera(900.0, 900.0, 640.0, 360.0, up=(0.0, -1.0, 0.0))
HEIGHTS = {"nose": 200.0, "eye": 190.0, "ear": 195.0, "shoulder": 260.0, "elbow": 330.0, "wrist": 400.0, "hip": 420.0, "knee": 560.0, "ankle": 690.0}


def line(now, x=640.0, hand=400.0):
    """Сообщение темы позы: человек стоит в столбце ``x``, правая кисть - на высоте ``hand``."""
    points = []
    for joint in people_pose.JOINTS:
        side, _, name = joint.rpartition("_")
        high = hand if joint == "right_wrist" else HEIGHTS[name]
        points.append((x + {"left": 30.0, "right": -30.0}.get(side, 0.0), high, 0.9))
    someone = people_pose.Person(0.9, (x - 60.0, min(150.0, hand), x + 60.0, 710.0), tuple(points))
    return people_pose.payload(people_pose.PoseFrame(now, 1280, 720, LENS, (someone,)))


class _String:
    def __init__(self, data=""):
        self.data = data


class _Node:
    """Узел: кто издаёт позу, что он слушает и что сказал."""

    def __init__(self, pose=True):
        self.pose, self.eyes, self.said, self.taken_off = pose, [], [], []

    def count_publishers(self, topic):
        return int(self.pose and topic == people_pose.TOPIC)

    def create_publisher(self, _type, topic, _qos):
        assert topic == hand_up.TOPIC
        return types.SimpleNamespace(publish=lambda message: self.said.append(hand_up.parse(message.data)))

    def create_subscription(self, _type, topic, callback, _qos):
        self.eyes.append((topic, callback))
        return self.eyes[-1]

    def destroy_subscription(self, eye):
        self.taken_off.append(eye[0])


@pytest.fixture
def robot(monkeypatch):
    messages = types.ModuleType("std_msgs.msg")
    messages.String = _String
    monkeypatch.setitem(sys.modules, "std_msgs", types.ModuleType("std_msgs"))
    monkeypatch.setitem(sys.modules, "std_msgs.msg", messages)
    state = types.SimpleNamespace(node=_Node(), wanted=False, now=100.0)
    state.look = HandLook(state.node, lambda: state.wanted, lambda: state.now)
    return state


@pytest.mark.unit
def test_people_are_looked_at_only_while_a_deed_waits_for_a_hand(robot):
    robot.look.tick()
    assert robot.node.eyes == [], "дела нет - ускоритель не занимаем"
    robot.wanted = True
    robot.look.tick()
    robot.look.tick()
    assert [topic for topic, _ in robot.node.eyes] == [people_pose.TOPIC]
    robot.wanted = False
    robot.look.tick()
    robot.look.tick()
    assert robot.node.taken_off == [people_pose.TOPIC]
    robot.wanted = True
    robot.look.tick()
    assert len(robot.node.eyes) == 2, "новое дело - смотрим снова"


@pytest.mark.unit
def test_the_hand_goes_to_the_dialog_with_its_place_in_the_frame(robot):
    robot.wanted = True
    robot.look.tick()
    [(_, see)] = robot.node.eyes
    for number in range(4):
        see(_String(line(number * 0.2, x=960.0, hand=100.0)))
    assert robot.node.said == [] and robot.look.place() is None, "ещё не секунда"
    see(_String(line(0.8, x=960.0, hand=100.0)))
    assert robot.node.said == [0.5] and robot.look.place() == 0.5
    see(_String(line(1.0, x=960.0)))
    see(_String("не JSON"))
    assert robot.node.said == [0.5], "опустил"


@pytest.mark.unit
def test_who_raised_the_hand_is_remembered_while_the_model_thinks(robot):
    robot.wanted = True
    robot.look.tick()
    for number in range(5):
        robot.node.eyes[0][1](_String(line(number * 0.2, x=320.0, hand=100.0)))
    robot.wanted = False
    robot.look.tick()
    robot.now += FRESH_S - 1
    assert robot.look.place() == -0.5, "дело уже сделано, а едем всё ещё к нему"
    robot.now += 2
    assert robot.look.place() is None


@pytest.mark.unit
def test_the_pose_that_is_off_cannot_be_waited_for(robot):
    assert robot.look.able()
    robot.node.pose = False
    assert not robot.look.able()
    assert not HandLook(None, lambda: True).able(), "тул без узла: каталог, стенд"
