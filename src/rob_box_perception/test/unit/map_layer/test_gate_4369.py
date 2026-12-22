"""Ворота локализации и очередь кадров перед слоем (ADR-0169 §2.4, #4369)."""

from __future__ import annotations

import math

import pytest

from rob_box_perception.map_layer import LayerFeed, LocalizationGate, MapFrame, MapLayer
from rob_box_perception.rtabmap_mode import LOCALIZATION, MAPPING, UNKNOWN

from .scene import pose, seen

ODOM = pose(0.0, 0.0)


class Robot:
    """Робот под воротами: едет, получает обновления rtabmap раз в секунду."""

    def __init__(self) -> None:
        self.gate = LocalizationGate()
        self.now = 0.0
        self.x = 0.0

    def start(self) -> "Robot":
        """Готовая карта, живой сторож, первая привязка и покой после неё."""
        self.gate.on_mode(LOCALIZATION, self.now)
        self.gate.on_map("дом", self.now)
        self.gate.on_guard(True, self.now)
        self.drive(0.0, linked=True)
        self.now += 10.0
        assert self.why() == ""
        return self

    def why(self) -> str:
        return self.gate.closed_because(self.now)

    def drive(self, metres: float, linked: bool = False, correction=ODOM) -> None:
        """Проехать прямо; привязка — в последнем обновлении."""
        updates = max(1, round(metres / 0.25))
        for update in range(1, updates + 1):
            self.now += 1.0
            self.x += metres / updates
            self.gate.on_update(pose(self.x, 0.0), correction, linked and update == updates, self.now)


def test_opens_when_everything_is_known_and_calm():
    robot = Robot()
    assert "unknown" in robot.why()
    robot.gate.on_mode(LOCALIZATION, robot.now)
    assert robot.why() == "активная карта неизвестна"
    robot.gate.on_map("дом", robot.now)
    assert robot.why() == "сторож локализации закрыт"
    robot.gate.on_guard(True, robot.now)
    assert "жду привязки" in robot.why()
    robot.drive(0.5, linked=True)
    assert robot.why() == "жду покоя ещё 10 с"
    robot.now += 10.0
    assert robot.why() == ""


@pytest.mark.parametrize("mode", [MAPPING, UNKNOWN])
def test_closed_while_not_localizing(mode):
    robot = Robot().start()
    robot.gate.on_mode(mode, robot.now)
    assert mode in robot.why()
    robot.gate.on_mode(LOCALIZATION, robot.now)
    robot.now += 60.0
    assert "жду привязки" in robot.why()


def test_other_map_needs_its_own_link():
    robot = Robot().start()
    robot.gate.on_map("дача", robot.now)
    robot.now += 60.0
    assert "карта сменилась" in robot.why()


def test_same_news_change_nothing():
    robot = Robot().start()
    robot.gate.on_mode(LOCALIZATION, robot.now)
    robot.gate.on_map("дом", robot.now)
    robot.gate.on_guard(True, robot.now)
    assert robot.why() == ""


def test_guard_that_lost_the_pose_needs_a_new_link():
    robot = Robot().start()
    robot.gate.on_guard(False, robot.now)
    assert robot.why() == "сторож локализации закрыт"
    robot.gate.on_guard(True, robot.now)
    robot.now += 60.0
    assert "жду привязки" in robot.why()
    robot.drive(0.5, linked=True)
    robot.now += 10.0
    assert robot.why() == ""


def test_long_way_without_a_link_closes():
    robot = Robot().start()
    robot.drive(1.25)
    assert robot.why() == ""
    robot.drive(0.5)
    assert "м пути без неё" in robot.why()


def test_links_on_the_way_keep_it_open():
    robot = Robot().start()
    for _ in range(40):
        robot.drive(0.5, linked=True)
    assert robot.why() == ""


def test_standing_robot_does_not_travel():
    """Стоя привязок нет, а поза дрожит на 3 см: это не путь."""
    robot = Robot().start()
    for update in range(3600):
        robot.now += 1.0
        robot.gate.on_update(pose(0.035 * (update % 2), 0.0), ODOM, False, robot.now)
    assert robot.why() == ""


def test_jump_with_a_link_needs_calm():
    robot = Robot().start()
    robot.drive(0.25, linked=True, correction=pose(0.3, 0.0))
    assert "жду покоя" in robot.why()
    robot.now += 10.0
    assert robot.why() == ""


def test_pose_moved_by_hand_needs_a_link():
    """Позу задали со стороны — человек или метки: верна ли она, скажет привязка."""
    robot = Robot().start()
    robot.drive(0.25, correction=pose(3.0, 1.0))
    robot.now += 60.0
    assert "без привязки" in robot.why()


@pytest.mark.parametrize("turn_deg, closes", [(4.0, False), (6.0, True)])
def test_turn_is_judged_at_the_robot(turn_deg, closes):
    """Поправка повернулась вокруг робота в 10 м от начала одометрии: сама она уехала на 0,7 м, робот — нет."""
    robot = Robot().start()
    robot.x = 10.0
    turn = math.radians(turn_deg)
    around = pose(10.0 - 10.0 * math.cos(turn), -10.0 * math.sin(turn), turn_deg)
    robot.drive(0.0, linked=True, correction=around)
    assert bool(robot.why()) is closes


def _frame(robot: Robot) -> MapFrame:
    return MapFrame(robot.now, pose(robot.x, 0.0), (seen("couch", 2.0, 0.0),))


def test_frame_waits_before_the_layer():
    robot, layer = Robot().start(), MapLayer()
    feed = LayerFeed(robot.gate)
    feed.put(_frame(robot), robot.now)
    feed.feed(layer, None, robot.now + 4.9)
    assert layer.items() == ()
    feed.feed(layer, None, robot.now + 5.0)
    assert len(layer.items()) == 1


def test_frame_before_a_jump_is_lost():
    robot, layer = Robot().start(), MapLayer()
    feed = LayerFeed(robot.gate)
    feed.put(_frame(robot), robot.now)
    robot.drive(0.25, linked=True, correction=pose(0.4, 0.0))
    robot.now += 60.0
    assert robot.why() == ""
    feed.feed(layer, None, robot.now)
    assert layer.items() == ()


def test_frame_behind_closed_gates_is_lost():
    robot, layer = Robot(), MapLayer()
    feed = LayerFeed(robot.gate)
    feed.put(_frame(robot), robot.now)
    robot.start()
    robot.now += 60.0
    feed.feed(layer, None, robot.now)
    assert layer.items() == ()


def test_layer_hears_that_the_position_is_found_again(monkeypatch):
    robot, layer = Robot().start(), MapLayer()
    feed, heard = LayerFeed(robot.gate), []
    monkeypatch.setattr(layer, "localization_restored", lambda: heard.append(robot.now))

    def show() -> int:
        for _ in range(3):
            feed.put(_frame(robot), robot.now)
        robot.now += 5.0
        feed.feed(layer, None, robot.now)
        return len(heard)

    assert show() == show() == 0
    robot.gate.on_guard(False, robot.now)
    robot.gate.on_guard(True, robot.now)
    robot.drive(0.5, linked=True)
    robot.now += 10.0
    assert show() == show() == 1
