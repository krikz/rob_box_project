"""Слои местной навигации на мостике: локальный костмап и траектория контроллера Nav2 (issue #5660).

Что проверяем:

* поза робота из одометрии и правило «поза едет в кадре, только если кадры совпали»;
* поза робота из контура корпуса — главный источник: на роботе одометрия идёт в другом кадре (``icp_odom``);
* клетки костмапа: −1 из OccupancyGrid становится 255, чужая решётка в канал не идёт;
* кадры ``costmap_local`` и ``nav_local_path`` читаются обратно теми же полями, что разбирает клиент;
* ``LocalNavStreams`` не шлёт чаще раза в секунду (костмап) и пяти раз в секунду (траектория);
* оба потока стоят в каталоге протокола.
"""

from __future__ import annotations

import array
import ast
import math
import re
import struct
from pathlib import Path
from types import SimpleNamespace

import msgpack
import pytest

from rob_box_core.bridge_protocol import STREAMS
from rob_box_quest.streams.local_nav import (
    COSTMAP_MAX_SIDE,
    COSTMAP_MIN_PERIOD_S,
    COST_UNKNOWN,
    FOOTPRINT_MAX_AGE_S,
    LOCAL_LAYER_STREAMS,
    LOCAL_PATH_MAX_POINTS,
    LOCAL_PATH_MIN_PERIOD_S,
    LOCAL_POSE_DEMAND,
    LocalNavStreams,
    costmap_cells,
    encode_costmap_local,
    encode_local_path,
    footprint_pose,
    local_layers_demand,
    odometry_pose,
    pose_in_frame,
)


def _odometry(x=1.0, y=2.0, yaw=0.5, frame="odom"):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=frame),
        pose=SimpleNamespace(
            pose=SimpleNamespace(
                position=SimpleNamespace(x=x, y=y, z=0.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)),
            )
        ),
    )


def _grid(width=4, height=3, frame="odom", data=None, resolution=0.05, origin=(-0.1, -0.2)):
    cells = data if data is not None else array.array("b", [0] * (width * height))
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=frame),
        info=SimpleNamespace(
            width=width,
            height=height,
            resolution=resolution,
            origin=SimpleNamespace(position=SimpleNamespace(x=origin[0], y=origin[1])),
        ),
        data=cells,
    )


def _path(points, frame="odom"):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=frame),
        poses=[SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y))) for x, y in points],
    )


# --- поза -------------------------------------------------------------------


def test_odometry_pose_reads_frame_position_and_yaw() -> None:
    frame, (x, y, yaw) = odometry_pose(_odometry(x=3.0, y=-1.5, yaw=1.2))

    assert frame == "odom"
    assert (x, y) == (3.0, -1.5)
    assert yaw == pytest.approx(1.2)


@pytest.mark.parametrize("message", [None, SimpleNamespace(), _odometry(x=float("nan"))])
def test_odometry_pose_is_none_without_a_usable_message(message) -> None:
    assert odometry_pose(message) is None


def test_pose_travels_only_in_its_own_frame() -> None:
    odometry = odometry_pose(_odometry())

    assert pose_in_frame(odometry, "odom") == odometry[1]
    assert pose_in_frame(odometry, "/odom") == odometry[1]
    assert pose_in_frame(odometry, "map") is None
    assert pose_in_frame(odometry, "") is None
    assert pose_in_frame(None, "odom") is None


# --- клетки -----------------------------------------------------------------


def test_cells_keep_costs_and_turn_unknown_into_255() -> None:
    data = array.array("b", [0, 50, 99, 100, -1, 1])

    cells = costmap_cells(data, 3, 2)

    assert cells == bytes([0, 50, 99, 100, COST_UNKNOWN, 1])


def test_cells_from_a_plain_list_are_the_same() -> None:
    assert costmap_cells([0, -1, 100, 7], 2, 2) == bytes([0, COST_UNKNOWN, 100, 7])


def test_grid_with_wrong_length_or_too_big_does_not_go_to_the_channel() -> None:
    assert costmap_cells([0, 0, 0], 2, 2) is None
    assert costmap_cells([0] * ((COSTMAP_MAX_SIDE + 1) * 2), COSTMAP_MAX_SIDE + 1, 2) is None
    assert costmap_cells([], 0, 0) is None


# --- кадры ------------------------------------------------------------------


def test_costmap_frame_reads_back_with_the_client_fields() -> None:
    payload = encode_costmap_local(
        frame="odom",
        resolution=0.05,
        width=2,
        height=2,
        origin_x=-2.5,
        origin_y=-2.5,
        cells=bytes([0, 99, 100, 255]),
        robot=(0.1, 0.2, 0.3),
        ts_ms=1234,
    )

    frame = msgpack.unpackb(payload, raw=False)

    assert frame == {
        "frame": "odom",
        "res": 0.05,
        "w": 2,
        "h": 2,
        "ox": -2.5,
        "oy": -2.5,
        "cells": bytes([0, 99, 100, 255]),
        "rx": 0.1,
        "ry": 0.2,
        "ryaw": 0.3,
        "ts_ms": 1234,
    }


def test_frames_without_a_pose_carry_nil_and_the_client_does_not_draw_them() -> None:
    costmap = msgpack.unpackb(
        encode_costmap_local(
            frame="odom", resolution=0.05, width=1, height=1, origin_x=0, origin_y=0, cells=b"\x00", robot=None, ts_ms=1
        ),
        raw=False,
    )
    path = msgpack.unpackb(encode_local_path(frame="odom", points=[(0, 0), (1, 0)], robot=None, ts_ms=1), raw=False)

    assert (costmap["rx"], costmap["ry"], costmap["ryaw"]) == (None, None, None)
    assert (path["rx"], path["ry"], path["ryaw"]) == (None, None, None)


def test_local_path_frame_packs_points_as_float32_pairs() -> None:
    payload = encode_local_path(frame="odom", points=[(0.0, 0.0), (0.5, -0.25)], robot=(1.0, 2.0, 0.0), ts_ms=5)

    frame = msgpack.unpackb(payload, raw=False)

    assert frame["n"] == 2
    assert struct.unpack("<4f", frame["xy"]) == (0.0, 0.0, 0.5, -0.25)
    assert (frame["rx"], frame["ry"], frame["ryaw"]) == (1.0, 2.0, 0.0)


# --- LocalNavStreams --------------------------------------------------------


@pytest.fixture
def streams():
    sent: list[tuple[str, dict]] = []
    clock = {"now": 100.0}
    state = {"odometry": _odometry(x=1.0, y=2.0, yaw=0.5)}
    local_nav = LocalNavStreams(
        lambda name, payload: sent.append((name, msgpack.unpackb(payload, raw=False))),
        lambda: state["odometry"],
        clock=lambda: clock["now"],
    )
    return local_nav, sent, clock, state


def test_costmap_goes_out_with_the_robot_pose_of_the_same_frame(streams) -> None:
    local_nav, sent, _clock, _state = streams

    local_nav.on_costmap(_grid(width=2, height=2, data=array.array("b", [0, 99, 100, -1])))

    name, frame = sent[0]
    assert name == "costmap_local"
    assert (frame["w"], frame["h"], frame["res"]) == (2, 2, 0.05)
    assert frame["cells"] == bytes([0, 99, 100, 255])
    assert (frame["rx"], frame["ry"]) == (1.0, 2.0)
    assert frame["ryaw"] == pytest.approx(0.5)


def test_costmap_is_sent_no_more_than_once_per_period(streams) -> None:
    local_nav, sent, clock, _state = streams

    local_nav.on_costmap(_grid())
    clock["now"] += COSTMAP_MIN_PERIOD_S / 2  # Nav2 публикует 2 раза в секунду
    local_nav.on_costmap(_grid())
    clock["now"] += COSTMAP_MIN_PERIOD_S / 2
    local_nav.on_costmap(_grid())

    assert [name for name, _frame in sent] == ["costmap_local", "costmap_local"]


def test_foreign_grid_does_not_spend_the_period(streams) -> None:
    """Битая решётка отброшена до дросселя: следующая годная уходит сразу."""
    local_nav, sent, _clock, _state = streams

    local_nav.on_costmap(_grid(width=2, height=2, data=[0, 0, 0]))
    local_nav.on_costmap(_grid())

    assert len(sent) == 1


def test_costmap_in_another_frame_goes_without_a_pose(streams) -> None:
    local_nav, sent, _clock, _state = streams

    local_nav.on_costmap(_grid(frame="map"))

    assert sent[0][1]["frame"] == "map"
    assert sent[0][1]["rx"] is None


def test_local_plan_goes_out_thinned_and_no_more_than_five_times_a_second(streams) -> None:
    local_nav, sent, clock, _state = streams
    long_plan = _path([(index * 0.01, 0.0) for index in range(400)])

    local_nav.on_local_plan(long_plan)
    clock["now"] += LOCAL_PATH_MIN_PERIOD_S / 2  # контроллер публикует 20 раз в секунду
    local_nav.on_local_plan(long_plan)
    clock["now"] += LOCAL_PATH_MIN_PERIOD_S / 2 + 0.001
    local_nav.on_local_plan(long_plan)

    assert [name for name, _frame in sent] == ["nav_local_path", "nav_local_path"]
    frame = sent[0][1]
    assert frame["n"] == LOCAL_PATH_MAX_POINTS
    points = struct.unpack(f"<{frame['n'] * 2}f", frame["xy"])
    assert points[0] == 0.0 and points[-2] == pytest.approx(3.99)
    assert frame["rx"] == 1.0


def test_plan_of_one_point_is_not_a_trajectory(streams) -> None:
    local_nav, sent, _clock, _state = streams

    local_nav.on_local_plan(_path([(0.0, 0.0)]))
    local_nav.on_local_plan(_path([]))

    assert sent == []


def test_without_odometry_frames_still_go_but_without_a_pose(streams) -> None:
    local_nav, sent, _clock, state = streams
    state["odometry"] = None

    local_nav.on_costmap(_grid())
    local_nav.on_local_plan(_path([(0.0, 0.0), (0.2, 0.0)]))

    assert [frame["rx"] for _name, frame in sent] == [None, None]


# --- каталог ----------------------------------------------------------------


def test_both_streams_are_in_the_protocol_catalog() -> None:
    by_name = {stream.ui_name: stream for stream in STREAMS}

    assert by_name["costmap_local"].topic_id == 0x1105
    assert by_name["costmap_local"].source == "/local_costmap/costmap"
    assert by_name["nav_local_path"].topic_id == 0x1106
    assert by_name["nav_local_path"].source == "/local_plan"
    assert len({stream.topic_id for stream in STREAMS}) == len(STREAMS)


# --- поза из контура корпуса (на роботе одометрия идёт в другом кадре) ---------

#: Контур корпуса, как его публикует костмап стоящего в начале кадра робота (замер на роботе 13.12.2026).
ROBOT_FOOTPRINT = [(0.336, 0.333), (0.336, -0.333), (-0.334, -0.333), (-0.334, 0.333)]


def _footprint(x=0.0, y=0.0, yaw=0.0, frame="odom", corners=None):
    """Контур корпуса робота в позе (x, y, yaw) кадра ``frame``."""
    points = []
    for corner_x, corner_y in corners if corners is not None else ROBOT_FOOTPRINT:
        points.append(
            SimpleNamespace(
                x=x + corner_x * math.cos(yaw) - corner_y * math.sin(yaw),
                y=y + corner_x * math.sin(yaw) + corner_y * math.cos(yaw),
            )
        )
    return SimpleNamespace(header=SimpleNamespace(frame_id=frame), polygon=SimpleNamespace(points=points))


def test_footprint_gives_the_robot_pose_in_the_costmap_frame() -> None:
    frame, (x, y, yaw) = footprint_pose(_footprint(x=3.2, y=-1.4, yaw=2.1))

    assert frame == "odom"
    # Центр корпуса смещён от base_footprint на миллиметр вперёд — это и есть погрешность положения.
    assert math.hypot(x - 3.2, y + 1.4) < 0.002
    assert yaw == pytest.approx(2.1)


def test_footprint_of_the_standing_robot_reads_as_the_origin() -> None:
    _frame, (x, y, yaw) = footprint_pose(_footprint())

    assert (x, y) == (pytest.approx(0.001), pytest.approx(0.0))
    assert yaw == pytest.approx(0.0)


@pytest.mark.parametrize(
    "message",
    [
        None,
        SimpleNamespace(),
        _footprint(corners=ROBOT_FOOTPRINT[:3]),
        _footprint(corners=[(0.0, 0.0)] * 4),
        _footprint(x=float("nan")),
    ],
)
def test_footprint_that_is_not_a_four_corner_body_gives_no_pose(message) -> None:
    assert footprint_pose(message) is None


def test_on_the_robot_the_pose_comes_from_the_footprint_not_from_the_odometry(streams) -> None:
    """Как на роботе: /odom в кадре icp_odom, костмап и контур — в odom."""
    local_nav, sent, _clock, state = streams
    state["odometry"] = _odometry(x=0.521, y=0.103, yaw=0.3, frame="icp_odom")

    local_nav.on_footprint(_footprint(x=0.0, y=0.0, yaw=0.0))
    local_nav.on_costmap(_grid())
    local_nav.on_local_plan(_path([(0.0, 0.0), (0.2, 0.0)]))

    for _name, frame in sent:
        assert frame["rx"] == pytest.approx(0.001)
        assert frame["ry"] == pytest.approx(0.0)
        assert frame["ryaw"] == pytest.approx(0.0)
    assert [name for name, _frame in sent] == ["costmap_local", "nav_local_path"]


def test_without_a_footprint_the_odometry_of_another_frame_gives_no_pose(streams) -> None:
    """То, что ушло на робота первой версией: слой приходил без позы и не рисовался."""
    local_nav, sent, _clock, state = streams
    state["odometry"] = _odometry(frame="icp_odom")

    local_nav.on_costmap(_grid())

    assert sent[0][1]["rx"] is None


def test_footprint_wins_over_the_odometry_of_the_same_frame(streams) -> None:
    local_nav, sent, _clock, _state = streams  # одометрия фикстуры: кадр odom, (1.0, 2.0, 0.5)

    local_nav.on_footprint(_footprint(x=4.0, y=5.0, yaw=1.0))
    local_nav.on_costmap(_grid())

    frame = sent[0][1]
    assert math.hypot(frame["rx"] - 4.0, frame["ry"] - 5.0) < 0.002
    assert frame["ryaw"] == pytest.approx(1.0)


def test_stale_footprint_is_not_used(streams) -> None:
    local_nav, sent, clock, state = streams
    state["odometry"] = None

    local_nav.on_footprint(_footprint(x=4.0, y=5.0))
    clock["now"] += FOOTPRINT_MAX_AGE_S + 0.1
    local_nav.on_costmap(_grid())

    assert sent[0][1]["rx"] is None


def test_footprint_of_another_frame_does_not_place_the_layer(streams) -> None:
    local_nav, sent, _clock, state = streams
    state["odometry"] = None

    local_nav.on_footprint(_footprint(frame="map"))
    local_nav.on_costmap(_grid(frame="odom"))

    assert sent[0][1]["rx"] is None


def test_broken_footprint_keeps_the_previous_pose(streams) -> None:
    local_nav, sent, _clock, state = streams
    state["odometry"] = None

    local_nav.on_footprint(_footprint(x=1.5, y=0.5))
    local_nav.on_footprint(_footprint(corners=ROBOT_FOOTPRINT[:2]))
    local_nav.on_costmap(_grid())

    assert sent[0][1]["rx"] == pytest.approx(1.501)


# --- служебная подписка на контур ------------------------------------------------


def test_footprint_subscription_lives_while_any_local_layer_is_watched() -> None:
    watched: set[str] = set()
    has_demand = local_layers_demand(lambda name: name in watched)

    assert has_demand(LOCAL_POSE_DEMAND) is False
    for stream in LOCAL_LAYER_STREAMS:
        watched.clear()
        watched.add(stream)
        assert has_demand(LOCAL_POSE_DEMAND) is True, stream
    watched.clear()
    watched.add("camera_rear")
    assert has_demand(LOCAL_POSE_DEMAND) is False
    assert has_demand("camera_rear") is True
    assert has_demand("nav_path") is False


def test_footprint_key_is_not_a_stream_of_the_catalog() -> None:
    """Клиент не может подписаться на служебный ключ: такого потока нет."""
    assert LOCAL_POSE_DEMAND not in {spec.ui_name for spec in STREAMS}
    assert set(LOCAL_LAYER_STREAMS) <= {spec.ui_name for spec in STREAMS}


# --- порядок углов в конфиге Nav2 ---------------------------------------------------

NAV2_PARAMS = Path(__file__).resolve().parents[5] / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"


def test_nav2_footprint_lists_the_two_front_corners_first() -> None:
    """Курс берётся от задней кромки к передней: первые два угла параметра footprint обязаны быть передними."""
    text = NAV2_PARAMS.read_text(encoding="utf-8")
    footprints = re.findall(r'^\s*footprint:\s*"(\[\[.*\]\])"', text, flags=re.MULTILINE)
    assert footprints, "параметр footprint в nav2_params.yaml не найден"
    for raw in footprints:
        corners = ast.literal_eval(raw)
        assert len(corners) == 4, raw
        assert corners[0][0] > 0 and corners[1][0] > 0, f"первые два угла не передние: {raw}"
        assert corners[2][0] < 0 and corners[3][0] < 0, f"последние два угла не задние: {raw}"

