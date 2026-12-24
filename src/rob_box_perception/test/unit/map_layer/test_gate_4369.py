"""Ворота локализации и очередь кадров перед слоем (ADR-0169 §2.4, #4369)."""

from __future__ import annotations

import math
from typing import Optional

import pytest

from rob_box_perception.map_layer import LayerFeed, LocalizationGate, MapFrame, MapLayer, Pose
from rob_box_perception.map_layer.portraits import YES, Answer
from rob_box_perception.rtabmap_mode import LOCALIZATION, MAPPING, UNKNOWN

from .scene import pose, seen

ODOM = pose(0.0, 0.0)


class Robot:
    """Робот под воротами: едет, получает обновления rtabmap раз в секунду."""

    def __init__(self) -> None:
        self.gate = LocalizationGate()
        self.now = 0.0
        self.x = 0.0
        self.path_m = 0.0

    def start(self) -> "Robot":
        """Готовая карта, живой сторож, первая привязка и покой после неё."""
        self.gate.on_mode(LOCALIZATION, self.now)
        self.gate.on_map("дом", self.now)
        self.gate.on_guard(True, self.now)
        self.drive(0.0, link=ODOM)
        self.now += 10.0
        assert self.why() == ""
        return self

    def why(self) -> str:
        return self.gate.closed_because(self.now)

    def drive(self, metres: float, link: Optional[Pose] = None) -> None:
        """Проехать прямо; ``link`` — поправка от привязки в последнем обновлении."""
        updates = max(1, round(metres / 0.25))
        for update in range(1, updates + 1):
            self.x += metres / updates
            self.path_m += metres / updates
            self.update(link if update == updates else None)

    def update(self, correction: Optional[Pose] = None) -> None:
        self.now += 1.0
        self.gate.on_update(pose(self.x, 0.0), correction, self.path_m, self.now)


def test_opens_when_everything_is_known_and_calm():
    robot = Robot()
    assert robot.why() == "режим rtabmap неизвестен"
    robot.gate.on_mode(LOCALIZATION, robot.now)
    assert robot.why() == "активная карта неизвестна"
    robot.gate.on_map("дом", robot.now)
    assert robot.why() == "сторож локализации закрыт"
    robot.gate.on_guard(True, robot.now)
    assert "жду привязки" in robot.why()
    robot.drive(0.5, link=ODOM)
    robot.now += 9.9
    assert robot.why() == "жду покоя"
    robot.now += 0.1
    assert robot.why() == ""


def test_guard_may_speak_after_the_link():
    """Нода поднялась у стоящего робота: первая привязка раньше первого слова сторожа, а второй стоя не будет."""
    robot = Robot()
    robot.gate.on_mode(LOCALIZATION, robot.now)
    robot.gate.on_map("дом", robot.now)
    robot.drive(0.0, link=ODOM)
    robot.gate.on_guard(True, robot.now)
    robot.now += 10.0
    assert robot.why() == ""


@pytest.mark.parametrize("mode, why", [(MAPPING, "идёт съёмка карты"), (UNKNOWN, "режим rtabmap неизвестен")])
def test_closed_while_not_localizing(mode, why):
    robot = Robot().start()
    robot.gate.on_mode(mode, robot.now)
    assert robot.why() == why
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
    robot.drive(0.5, link=ODOM)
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
        robot.drive(0.5, link=ODOM)
    assert robot.why() == ""


def test_standing_robot_does_not_travel():
    """Стоя привязок нет, поза дрожит на 3 см, а одометрия насчитывает за час сотню метров: это не путь."""
    robot = Robot().start()
    for update in range(3600):
        robot.x = 0.035 * (update % 2)
        robot.path_m += 0.03
        robot.update()
    assert robot.why() == ""


def test_jump_with_a_link_needs_calm():
    robot = Robot().start()
    robot.drive(0.25, link=pose(0.3, 0.0))
    assert robot.why() == "жду покоя"
    robot.now += 10.0
    assert robot.why() == ""


@pytest.mark.parametrize("shift, closes", [(0.2, False), (0.3, True)])
def test_pose_that_moved_further_than_the_robot_needs_a_link(shift, closes):
    """Между привязками поправка не меняется: поза уехала сама — её сдвинули."""
    robot = Robot().start()
    robot.x += shift
    robot.drive(0.25)
    robot.now += 60.0
    assert ("сдвинули без привязки" in robot.why()) is closes


def test_updates_lost_on_the_way_are_not_a_jump():
    """Пять секунд обновлений не дошло, робот за них проехал метр: путь одометрии вырос на столько же."""
    robot = Robot().start()
    robot.x += 1.0
    robot.path_m += 1.0
    robot.update()
    assert robot.why() == ""


def test_odometry_that_started_over_needs_a_link():
    """Путь убыл — узел или одометрия перезапустились; привязка в том же обновлении уже новая."""
    robot = Robot().start()
    robot.drive(0.5, link=ODOM)
    robot.path_m = 0.0
    robot.update()
    robot.now += 60.0
    assert "началась заново" in robot.why()
    robot.drive(0.5, link=ODOM)
    robot.path_m = 0.0
    robot.update(ODOM)
    assert robot.why() == "жду покоя"


def test_pose_set_from_outside_needs_a_fresh_link():
    """Позу задал человек или метки. Первое обновление после этого узел мог считать ещё со старой позой."""
    robot = Robot().start()
    robot.gate.on_pose_set(robot.now)
    robot.update(ODOM)
    robot.now += 60.0
    assert "позу задали со стороны" in robot.why()
    robot.update(ODOM)
    robot.now += 10.0
    assert robot.why() == ""


@pytest.mark.parametrize("turn_deg, closes", [(4.0, False), (6.0, True)])
def test_turn_is_judged_at_the_robot(turn_deg, closes):
    """Поправка повернулась вокруг робота в 10 м от начала одометрии: сама она уехала на 0,7 м, робот — нет."""
    robot = Robot().start()
    robot.x = 10.0
    turn = math.radians(turn_deg)
    around = pose(10.0 - 10.0 * math.cos(turn), -10.0 * math.sin(turn), turn_deg)
    robot.drive(0.0, link=around)
    assert bool(robot.why()) is closes


def _frame(robot: Robot) -> MapFrame:
    return MapFrame(robot.now, pose(robot.x, 0.0), (seen("couch", 2.0, 0.0),))


def test_frame_waits_for_a_link_by_a_later_scan():
    """Привязка по скану, снятому раньше кадра, о его позе ничего не говорит."""
    robot, layer = Robot().start(), MapLayer()
    feed = LayerFeed(robot.gate)
    feed.put(_frame(robot), robot.now)
    robot.gate.on_update(pose(robot.x, 0.0), ODOM, robot.path_m, robot.now - 0.1)
    robot.drive(0.25)
    feed.feed(layer, None, robot.now)
    assert layer.items() == ()
    robot.drive(0.25, link=ODOM)
    feed.feed(layer, None, robot.now)
    assert len(layer.items()) == 1


def test_link_by_a_scan_of_the_same_moment_is_enough():
    """Кадр и скан сняты в один миг — поза у них одна: и кадр, и ответ модели о нём годятся."""
    robot, layer = Robot().start(), MapLayer()
    feed = LayerFeed(robot.gate)
    feed.put(_frame(robot), robot.now)
    feed.put_answer(Answer("a1", robot.now, YES))
    robot.gate.on_update(pose(robot.x, 0.0), ODOM, robot.path_m, robot.now)
    feed.feed(layer, None, robot.now)
    assert len(layer.items()) == 1
    assert feed.answers() == [Answer("a1", robot.now, YES)]


@pytest.mark.parametrize("stood_sec, reached", [(29.0, 1), (31.0, 0)])
def test_frame_does_not_wait_forever(stood_sec, reached):
    robot, layer = Robot().start(), MapLayer()
    feed = LayerFeed(robot.gate)
    feed.put(_frame(robot), robot.now)
    robot.now += stood_sec
    feed.feed(layer, None, robot.now)
    robot.update(ODOM)
    feed.feed(layer, None, robot.now)
    assert len(layer.items()) == reached


def test_robot_carried_away_teaches_nothing():
    """Унесли и поставили: поза у робота прежняя, привязок нет ни пока стоит, ни потом в пути — до верной."""
    robot, layer = Robot().start(), MapLayer()
    feed = LayerFeed(robot.gate)

    def look(metres: float, link: Optional[Pose] = None) -> None:
        feed.put(_frame(robot), robot.now)
        robot.drive(metres, link)
        feed.feed(layer, None, robot.now)

    for _ in range(40):
        look(0.0)
    for _ in range(8):
        look(0.25)
    assert "м пути без неё" in robot.why()
    look(0.25, link=pose(7.0, 3.0))
    assert layer.items() == ()


def test_frame_before_a_jump_is_lost():
    robot, layer = Robot().start(), MapLayer()
    feed = LayerFeed(robot.gate)
    feed.put(_frame(robot), robot.now)
    robot.drive(0.25, link=pose(0.4, 0.0))
    robot.now += 60.0
    assert robot.why() == ""
    feed.feed(layer, None, robot.now)
    assert layer.items() == ()


def test_frame_behind_closed_gates_is_lost():
    """Снят, пока ждали покоя: к следующей привязке ворота уже открыты, а верить его позе всё равно нельзя."""
    robot, layer = Robot().start(), MapLayer()
    feed = LayerFeed(robot.gate)
    robot.drive(0.25, link=pose(0.3, 0.0))
    assert robot.why() == "жду покоя"
    feed.put(_frame(robot), robot.now)
    robot.now += 10.0
    robot.update(pose(0.3, 0.0))
    assert robot.why() == ""
    feed.feed(layer, None, robot.now)
    assert layer.items() == ()


def test_layer_hears_that_the_position_is_found_again(monkeypatch):
    robot, layer = Robot().start(), MapLayer()
    feed, heard = LayerFeed(robot.gate), []
    monkeypatch.setattr(layer, "localization_restored", lambda: heard.append(robot.now))

    def show() -> int:
        for _ in range(3):
            feed.put(_frame(robot), robot.now)
        robot.update(ODOM)
        feed.feed(layer, None, robot.now)
        return len(heard)

    assert show() == show() == 0
    robot.gate.on_guard(False, robot.now)
    robot.gate.on_guard(True, robot.now)
    robot.drive(0.5, link=ODOM)
    robot.now += 10.0
    assert show() == show() == 1
