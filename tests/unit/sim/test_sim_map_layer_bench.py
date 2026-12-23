"""Прогон слоя карты в симе (#4369) без ROS: вместо Gazebo - тележка, кадры, запись и руление настоящие."""

from __future__ import annotations

import itertools
import math
from typing import Callable, Iterator

import pytest
from rob_box_nav_common import map_layer_status
from rob_box_perception import camera_frame
from rob_box_perception.observation_frames import NoTransform, RigidTransform, TransformStale
from rob_box_sim.building_survey import PIVOT_M, SPAWN, Drive, Leg, pivot_of
from rob_box_sim.geometry2d import Pose2D, wrap_angle
from rob_box_sim.map_layer_lap import Lap
from rob_box_sim.map_layer_scene import RIDES, SHIFTED, TAKEN_OUT, Ride, furnished
from rob_box_sim.robot_camera import CAMERA
from rob_box_sim.truth_detections import TruthCamera

from rob_box_sim import map_layer_bench as bench

STALE, UNKNOWN = "transform_stale", "no_transform"


class FakeStand:
    """Тележка: едет, как велит стик, и своё место знает.

    Слой начинает собирать через три секунды, если робот шевельнулся: стоя rtabmap к карте не привязывается.
    """

    def __init__(self, wall_x: float = math.inf) -> None:
        self.now, self.pose = 100.0, SPAWN
        self.turned = 0.0
        self.frames: list[camera_frame.CameraFrame] = []
        #: Когда и куда толкали стик.
        self.pushes: list[tuple[float, float, float]] = []
        self.layer_spoke_at = math.inf
        self._wall_x = wall_x
        self._places: dict[float, Pose2D] = {}
        self._heard: Callable[[str], None] | None = None

    def truths(self) -> Iterator[bench.Tick]:
        while True:
            self._places[self.now] = self.pose
            yield self.now, self.pose
            self.now += bench.TICK_S
            self._roll(*self.pushes[-1][1:] if self.pushes else (0.0, 0.0))
            linked = self.now > 103.0 and self.turned > 0.1
            if self._heard is not None and linked and math.isinf(self.layer_spoke_at):
                self.layer_spoke_at = self.now
                self._heard(map_layer_status.payload(self.now, "building", True, "", []))

    def push(self, forward: float, turn: float) -> None:
        self.pushes.append((self.now, forward, turn))

    def locate(self, stamp: float) -> tuple[Pose2D, str]:
        return self._places[stamp], "ok"

    def show(self, text: str) -> None:
        self.frames.append(camera_frame.parse(text))

    def listen(self, heard: Callable[[str], None]) -> None:
        self._heard = heard

    def _roll(self, forward: float, turn: float) -> None:
        x, y = pivot_of(self.pose)
        self.turned = max(self.turned, abs(self.pose.yaw))
        yaw = wrap_angle(self.pose.yaw + turn * bench.TICK_S)
        step = forward * bench.TICK_S if x < self._wall_x else 0.0
        x, y = x + step * math.cos(yaw), y + step * math.sin(yaw)
        self.pose = Pose2D(x + PIVOT_M * math.cos(yaw), y + PIVOT_M * math.sin(yaw), yaw)


# ── Камера на ходу ───────────────────────────────────────────────────────────


Sent = list[tuple[float, camera_frame.CameraFrame]]


def film(place_at: Callable[[float, float], tuple[Pose2D | None, str]], seconds: float) -> tuple[Lap, Sent]:
    """Робот от нуля едет на восток, 1 м/с: запись проезда и что ушло слою и когда.

    ``place_at(now, stamp)`` - что робот в ``now`` знает о своём месте в ``stamp``.
    """
    scene, lap, sent = furnished(), Lap("S1"), []
    now = 0.0
    shutter = bench.Shutter(
        lap,
        TruthCamera(scene.boxes, scene.classes),
        lambda stamp: place_at(now, stamp),
        lambda text: sent.append((now, camera_frame.parse(text))),
    )
    for step in range(round(seconds / bench.TICK_S) + 1):
        now = step * bench.TICK_S
        shutter.tick(now, Pose2D(now, 0.0, 0.0))
    return lap, sent


def test_frame_gets_the_place_robot_had_at_its_moment():
    """Место на карте приходит на 0.2 с позже истины - кадр его ждёт, а не берёт прежнее."""

    def late(now: float, stamp: float):
        return (Pose2D(stamp, 0.5, 0.0), "ok") if now >= stamp + 0.2 else (None, STALE)

    lap, sent = film(late, 2.0)
    stamps = [0.0, 0.5, 1.0, 1.5]  # кадр на 2.0 с ещё ждёт
    assert [sample.t for sample in lap.samples] == pytest.approx(stamps)
    assert [sample.truth[:2] for sample in lap.samples] == [pytest.approx((stamp, 0.0)) for stamp in stamps]
    assert [sample.estimate[:2] for sample in lap.samples] == [pytest.approx((stamp, 0.5)) for stamp in stamps]
    assert [now for now, _ in sent] == pytest.approx([stamp + 0.2 for stamp in stamps])
    assert [frame.stamp for _, frame in sent] == pytest.approx(stamps)
    # Камера - там, где робот себя считает, а не где он на самом деле.
    assert sent[1][1].camera[:2] == pytest.approx((0.5 + CAMERA.x, 0.5 + CAMERA.y), abs=0.01)


@pytest.mark.parametrize(("status", "wait_s"), [(STALE, bench.POSE_WAIT_S), (UNKNOWN, 0.0)])
def test_frame_goes_without_a_place_when_there_is_none(status, wait_s):
    """Места нет в дереве - ждать нечего; опаздывает - кадр ждёт свой срок. Слой узнаёт причину."""
    lap, sent = film(lambda now, stamp: (None, status), 1.2)
    assert [now - frame.stamp for now, frame in sent] == pytest.approx([wait_s] * len(sent), abs=0.01)
    assert len(sent) >= 2
    assert {(frame.camera, frame.camera_status) for _, frame in sent} == {(None, status)}
    assert [sample.estimate for sample in lap.samples] == [None] * len(sent)


@pytest.mark.parametrize(
    ("answer", "place", "status"),
    [
        (RigidTransform((1.0, 2.0, 0.0), (0.0, 0.0, math.sin(0.25), math.cos(0.25))), (1.0, 2.0, 0.5), "ok"),
        (NoTransform("нет map"), None, UNKNOWN),
        (TransformStale("нет на этот штамп"), None, STALE),
    ],
)
def test_place_is_the_robot_on_the_map_or_the_reason_why_not(answer, place, status):
    asked = []

    def lookup(*question):
        asked.append(question)
        if isinstance(answer, Exception):
            raise answer
        return answer

    pose, reason = bench.locate(lookup, 12.5)
    assert reason == status
    assert (pose and (pose.x, pose.y, pose.yaw)) == (place and pytest.approx(place))
    assert asked == [("map", "base_footprint", 12.5, 0.0)]


# ── Можно ли ехать ───────────────────────────────────────────────────────────


def seen(truth: Pose2D, estimate: Pose2D | None, collecting: bool | None = True) -> Lap:
    """Проезд, где робот снял один кадр. ``collecting=None`` - слой ещё молчит."""
    lap = Lap("S1")
    camera = TruthCamera([], {})
    lap.saw(1.0, truth, estimate, camera.look(truth))
    if collecting is not None:
        why = "" if collecting else "нет привязки"
        lap.heard(map_layer_status.payload(1.0, "building", collecting, why, []))
    return lap


FAR = Pose2D(5.0, 0.0, 0.0)


@pytest.mark.parametrize(
    ("lap", "carried_to", "missing"),
    [
        (Lap("S1"), None, ["кадров нет"]),
        (seen(SPAWN, Pose2D(0.2, 0.0, 0.0)), None, []),
        (seen(SPAWN, None), None, ["робот не знает, где он на карте"]),
        (seen(SPAWN, Pose2D(0.0, 0.5, 0.0)), None, ["робот ошибается местом на 0.5 м"]),
        (seen(SPAWN, SPAWN, collecting=None), None, ["слой молчит"]),
        (seen(SPAWN, SPAWN, collecting=False), None, ["слой не собирает: нет привязки"]),
        # Перенесённый робот места не знает, и слой ему не верит - так и должно быть, ехать можно.
        (seen(FAR, SPAWN, collecting=False), FAR, []),
        (seen(FAR, None, collecting=None), FAR, ["слой молчит"]),
        (seen(SPAWN, SPAWN), FAR, ["робот не перенесён, до места 5.0 м"]),
    ],
)
def test_robot_starts_only_when_the_lap_will_mean_something(lap, carried_to, missing):
    assert bench.lacks(lap, carried_to) == missing


def test_waiting_ends_with_the_reasons():
    ticks = ((100.0 + second, SPAWN) for second in range(1000))
    with pytest.raises(SystemExit, match="ехать нельзя: робот не знает, где он на карте; слой молчит"):
        bench.wait_ready(ticks, seen(SPAWN, None, collecting=None), None, lambda forward, turn: None)
    assert next(ticks)[0] - 100.0 == pytest.approx(bench.READY_S + 2.0)


def waiting(lap: Lap, carried_to: Pose2D | None, seconds: float) -> FakeStand:
    """Стенд через ``seconds`` ожидания, которое так и не кончилось."""
    stand = FakeStand()
    ticks = itertools.islice(stand.truths(), round(seconds / bench.TICK_S) + 1)
    bench.wait_ready(ticks, lap, carried_to, stand.push)
    return stand


def test_robot_turns_there_and_back_until_the_layer_gets_its_link():
    """Стоя rtabmap привязок не даёт, и слой ждал бы вечно. С места робот при этом не уходит."""
    stand = waiting(seen(SPAWN, SPAWN, collecting=False), None, 4 * bench.SWING_S)
    assert {forward for _, forward, _ in stand.pushes} == {0.0}
    assert stand.turned == pytest.approx(bench.SWING_RADPS * bench.SWING_S, abs=0.03)
    assert stand.pose.yaw == pytest.approx(0.0, abs=0.05)
    assert pivot_of(stand.pose) == pytest.approx(pivot_of(SPAWN), abs=0.01)


def test_ready_robot_lets_the_stick_go_and_a_carried_one_never_touches_it():
    ready = waiting(seen(SPAWN, SPAWN), None, 1.0)
    assert [push[1:] for push in ready.pushes] == [(0.0, 0.0)]
    # Перенесённый ищет себя уже в дороге: повернись он сейчас, ворота слоя закрылись бы раньше, чем начнётся проезд.
    assert waiting(seen(SPAWN, SPAWN, collecting=False), FAR, 5.0).pushes == []


# ── Проезд ───────────────────────────────────────────────────────────────────

CORNER = [Leg("ahead", 1.0, 0.0), Leg("door", 1.0, 1.0, slow=True)]


def test_drive_follows_the_legs_and_lets_the_stick_go():
    stand = FakeStand()
    bench.drive(stand.truths(), CORNER, stand.push)
    assert pivot_of(stand.pose) == pytest.approx((1.0, 1.0), abs=0.06)
    assert stand.pushes[-1][1:] == (0.0, 0.0)
    assert max(forward for _, forward, _ in stand.pushes) == pytest.approx(Drive.v_max)


def test_robot_that_does_not_move_ends_the_run():
    """Застрял в отрезке - дальше числа не про слой: прогон кончен, отрезок и место названы."""
    stand = FakeStand(wall_x=0.5)
    with pytest.raises(SystemExit, match=r"ahead: робот встал у \(0\.6\d, -?0\.00\)"):
        bench.drive(stand.truths(), CORNER, stand.push)


def test_lap_is_filmed_from_the_first_to_the_last_second(monkeypatch, tmp_path):
    monkeypatch.setitem(RIDES, "S3", Ride(CORNER, TAKEN_OUT, SHIFTED))
    stand = FakeStand()
    lap = bench.record(stand, "S3", seed=1)
    assert (lap.scenario, tuple(lap.without)) == ("S3", TAKEN_OUT)
    assert lap.moved == {name: list(shift) for name, shift in SHIFTED.items()}
    # Камера снимает и стоя: иначе слой не начал бы собирать.
    began = next(now for now, forward, _ in stand.pushes if forward > 0.0)
    assert lap.samples[0].t == 100.0 and began >= stand.layer_spoke_at
    steps = {round(b.t - a.t, 2) for a, b in zip(lap.samples, lap.samples[1:])}
    assert steps == {bench.FRAME_S}
    assert [frame.stamp for frame in stand.frames] == [sample.t for sample in lap.samples]
    # В конце робот стоит, а слой договаривает.
    drove = max(now for now, forward, turn in stand.pushes if (forward, turn) != (0.0, 0.0))
    assert stand.now - drove >= bench.LINGER_S and lap.samples[-1].t > drove
    path = tmp_path / "1-s3.json"
    lap.save(path)
    assert Lap.load(path) == lap


def test_survey_drives_through_every_room(monkeypatch):
    """Карту снимают тем же путём, которым потом едут; доехав, отпускают стик."""
    driven = []

    def drive(ticks, legs, push):
        driven.extend(legs)
        push(0.3, 0.0)

    monkeypatch.setattr(bench, "drive", drive)
    stand = FakeStand()
    bench.survey(stand)
    assert driven == list(RIDES["S1"].legs)
    assert stand.pushes[-1][1:] == (0.0, 0.0)
    assert stand.now - 100.0 == pytest.approx(bench.LINGER_S, abs=0.2)
