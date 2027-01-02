"""Съёмка с названиями комнат в симе: где робот назвал комнату и где её точка на готовой карте."""

import math
from types import SimpleNamespace

import pytest

from rob_box_sim import name_rooms_ride as nr
from rob_box_sim.geometry2d import Pose2D
from rob_box_sim.map_layer_scene import rooms_route

QUARTER = math.pi / 2


def room(truth=(45.0, 2.7, QUARTER), said=(44.6, 2.7, QUARTER), kept=(45.1, 2.7, QUARTER)):
    return nr.Named("аудитория 205", truth, said, kept)


def test_the_point_is_judged_on_the_finished_map():
    survey = nr.Survey((room(),), "Карта сохранена.", {})
    assert nr.failures(survey) == []
    assert nr.report(survey) == [
        "«Карта сохранена.»", "аудитория 205: мимо на 0.40 м, когда назвали, и на 0.10 м на карте"]


@pytest.mark.parametrize("kept", [(45.4, 2.7, QUARTER), (45.0, 2.7, QUARTER + 0.2)])
def test_a_point_off_its_room_is_a_failure(kept):
    survey = nr.Survey((room(kept=kept),), "", {})
    assert len(nr.failures(survey)) == 1 and nr.report(survey)[-1].startswith("НЕ ВЗЯТО: аудитория 205")


def test_nothing_named_is_a_failure():
    assert nr.failures(nr.Survey((), "", {})) == ["ни одной комнаты не названо"]


def test_every_room_of_the_route_has_its_name():
    names = [nr.label_of(leg.name) for leg in rooms_route()]
    assert "аудитория 205" in names and "столовая" in names
    assert nr.label_of("room_205_axis") is None and nr.label_of("home") is None


class Stand:
    """Робот, который доезжает мгновенно: стик не нужен."""

    def __init__(self):
        self.pose, self.now = Pose2D(0.0, 0.0, 0.0), 0.0

    def truths(self):
        while True:
            self.now += 0.05
            yield self.now, self.pose

    def push(self, forward, turn):
        pass


class Store:
    def __init__(self):
        self.points = {}

    def list_waypoints(self):
        return [{"name": name, "x": x, "y": y, "theta": yaw} for name, (x, y, yaw) in self.points.items()]


def test_a_room_is_named_where_the_robot_stands_and_kept_after_the_survey(monkeypatch):
    stand, store = Stand(), Store()

    def arrive(ticks, legs, push):
        stand.pose = Pose2D(legs[-1].x, legs[-1].y, QUARTER)
        next(ticks)

    def save(name):
        store.points[name.lower()] = (stand.pose.x - 0.4, stand.pose.y, QUARTER)
        return SimpleNamespace(success=True, data=dict(zip(("x", "y", "theta"), store.points[name.lower()])))

    def finish():
        store.points = {name: (x + 0.4, y, yaw) for name, (x, y, yaw) in store.points.items()}
        return SimpleNamespace(success=True, message="Карта сохранена.", data={"points": "аудитория 205"})

    monkeypatch.setattr(nr, "drive", arrive)
    survey = nr.go(stand, SimpleNamespace(execute=save), SimpleNamespace(execute=finish), store, ["room_205"])

    assert [named.label for named in survey.rooms] == ["аудитория 205"]
    assert survey.rooms[0].off_m(survey.rooms[0].said) == pytest.approx(0.4)
    assert nr.failures(survey) == [] and survey.data == {"points": "аудитория 205"}


@pytest.mark.parametrize("broken", ["save", "finish"])
def test_a_refusal_of_the_tool_ends_the_survey(monkeypatch, broken):
    monkeypatch.setattr(nr, "drive", lambda ticks, legs, push: next(ticks))
    fine = SimpleNamespace(execute=lambda *_: SimpleNamespace(success=True, data={"x": 0.0, "y": 0.0, "theta": 0.0}, message=""))
    refused = SimpleNamespace(execute=lambda *_: SimpleNamespace(success=False, error="rtabmap молчит"))
    with pytest.raises(SystemExit, match="rtabmap молчит"):
        nr.go(Stand(), refused if broken == "save" else fine, refused if broken == "finish" else fine, Store(), ["room_205"])
