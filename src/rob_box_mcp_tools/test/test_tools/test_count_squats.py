"""Тул ``count_squats`` (#7602): отвечает сразу, считает в своём потоке и кончает сам.

Вместо программы ``watch`` - её подмена на Питоне с тем же разговором: углы строками внутрь, события строками JSON наружу.
"""

from __future__ import annotations

import sys
import time
import types

import pytest

from rob_box_mcp_tools.core import squats
from rob_box_nav_common import people_pose

from .._ros_stubs import ROS_MODULES, RosStubs
from ..test_squats import frame, person

_ros = RosStubs((*ROS_MODULES, "rob_box_dialog_msgs", "rob_box_dialog_msgs.msg"))
with _ros:
    from rob_box_mcp_tools.tools import count_squats
_ros_stubs = _ros.fixture()

pytestmark = pytest.mark.unit

WATCH = """
import json, sys

def tell(**event):
    print(json.dumps(event, ensure_ascii=False), flush=True)

count, low = 0, False
for line in sys.stdin:
    thigh = line.split(",")[3]
    bend = -float(thigh) if thigh else 0.0
    if low and bend < 20:
        count += 1
        tell(**{"is": "rep"}, count=count, say=str(count), marks={"thigh": 90, "back": 30})
        if count == 2:
            tell(**{"is": "say"}, say="Глубже.")
    low = bend > 45 or (low and bend >= 20)
tell(**{"is": "run"}, say=f"Приседаний: {count}.")
"""


class Node:
    """Узел с темами, которые тест наполняет сам."""

    def __init__(self, publishers=1):
        self.publishers, self.ears, self.log = publishers, {}, []
        record = types.SimpleNamespace(**dict.fromkeys(("info", "warning", "error", "debug"), self.log.append))
        self.get_logger = lambda: record

    def count_publishers(self, topic):
        assert topic == people_pose.TOPIC
        return self.publishers

    def create_subscription(self, kind, topic, callback, qos):
        self.ears[topic] = callback
        return topic

    def destroy_subscription(self, topic):
        del self.ears[topic]


class Voice:
    """Что сказано вслух; последнее ещё звучит."""

    def __init__(self):
        self.said, self.hushed = [], []

    def __call__(self, text):
        self.said.append(text)
        return types.SimpleNamespace(talking=lambda: self.said[-1] == text, hush=lambda: self.hushed.append(text))


@pytest.fixture
def stand(tmp_path):
    program = tmp_path / "watch.py"
    program.write_text(WATCH, encoding="utf-8")
    node, voice = Node(), Voice()
    tool = count_squats.CountSquatsTool(node, voice, (sys.executable, "-X", "utf8", str(program)))
    return types.SimpleNamespace(node=node, voice=voice, tool=tool, now=0.0)


def until(ready, seconds=10.0):
    """Дождаться: тул работает в своём потоке."""
    end = time.monotonic() + seconds
    while not ready():
        assert time.monotonic() < end, "не дождались"
        time.sleep(0.01)


def show(stand, seconds, *people):
    """Кадры с позой, пять на секунду."""
    for _ in range(round(seconds * 5)):
        text = people_pose.payload(frame(stand.now, *people))
        stand.node.ears[people_pose.TOPIC](types.SimpleNamespace(data=text))
        stand.now += 0.2


def squat(stand):
    for thigh in (30, 70, 90, 90, 60, 20):
        show(stand, 0.2, person(thigh=thigh, back=thigh / 3, shin=thigh / 4))
    show(stand, 0.8, person())


def test_it_counts_aloud_and_ends_by_itself(stand):
    answer = stand.tool.execute()
    assert answer.success and answer.data["summary"] == squats.start_words(0)
    until(lambda: people_pose.TOPIC in stand.node.ears)
    show(stand, 2.0, person())
    for _ in range(3):
        squat(stand)
    until(lambda: "3!" in stand.voice.said)
    assert stand.voice.said == [squats.READY, "1!", "2!", "Глубже.", "3!"]
    show(stand, squats.REST_S + 1.0, person())
    until(lambda: not stand.node.ears)
    assert stand.voice.said[-1] == "Приседаний: 3."


def test_a_new_count_is_worth_more_than_the_words_not_said_yet(stand):
    stand.tool.execute()
    until(lambda: people_pose.TOPIC in stand.node.ears)
    show(stand, 2.0, person())
    for _ in range(3):
        squat(stand)
    until(lambda: "3!" in stand.voice.said)
    assert "Глубже." in stand.voice.hushed


@pytest.mark.parametrize("reason, stops", [("tier1 stop_all", True), ("set_stopped", False)])
def test_enough_ends_the_set(stand, reason, stops):
    """«Хватит» - диалог снимает речь с причиной ``tier1 …``; свои отмены тула не останавливают."""
    stand.tool.execute()
    until(lambda: people_pose.TOPIC in stand.node.ears)
    show(stand, 2.0, person())
    squat(stand)
    until(lambda: "1!" in stand.voice.said)
    stand.node.ears["/voice/speech/cancel"](types.SimpleNamespace(reason=reason))
    squat(stand) if not stops else None
    until(lambda: ("Приседаний: 1." if stops else "2!") in stand.voice.said)


def test_one_set_at_a_time_and_then_another(stand):
    stand.tool.execute(goal=1)
    until(lambda: people_pose.TOPIC in stand.node.ears)
    busy = stand.tool.execute()
    assert not busy.success and busy.data["reason"] == count_squats.BUSY
    show(stand, 2.0, person())
    squat(stand)
    until(lambda: not stand.node.ears)
    assert f"1! {squats.GOAL}" in stand.voice.said
    until(lambda: stand.tool.execute().success)


def test_without_the_pose_or_the_program_it_says_so(stand, tmp_path):
    blind = count_squats.CountSquatsTool(Node(publishers=0), stand.voice, (sys.executable,)).execute()
    assert not blind.success and blind.data["reason"] == count_squats.POSE_OFF and blind.data["summary"]
    lonely = count_squats.CountSquatsTool(Node(), stand.voice, (str(tmp_path / "нет"),)).execute()
    assert not lonely.success and lonely.data["reason"] == count_squats.NO_WATCH


def test_when_the_eyes_go_dark_it_admits_it(stand, monkeypatch):
    monkeypatch.setattr(count_squats, "SILENT_S", 0.3)
    stand.tool.execute()
    until(lambda: stand.voice.said == [count_squats.BLIND])
    until(lambda: not stand.node.ears)


def test_a_broken_program_does_not_hold_the_tool(stand, tmp_path):
    program = tmp_path / "broken.py"
    program.write_text("raise SystemExit(1)", encoding="utf-8")
    tool = count_squats.CountSquatsTool(stand.node, stand.voice, (sys.executable, str(program)))
    tool.execute()
    until(lambda: people_pose.TOPIC in stand.node.ears)
    time.sleep(0.5)
    show(stand, 3.0, person())
    until(lambda: not stand.node.ears)
    assert any("подход" in str(line) for line in stand.node.log)
    until(lambda: tool.execute().success)
