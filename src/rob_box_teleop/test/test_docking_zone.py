"""Сторож корпуса на стыковке (#6302): стена за станцией не преграда, всё, что ближе неё, — преграда.

Узел настоящий, на заглушках rclpy (conftest); робот, скан, дальномеры и их задержки — модель из test_floor_points.
Заезд — как в симе станции 29.12.2026: стена в 0.13 м за задним краем стоящего робота, сервер ведёт его задом на
0.05–0.15 м/с и пишет место стоянки в ``icp_odom`` — курсом на станцию, навстречу курсу робота.
"""

import math
import sys
import types

import numpy as np
import pytest

from rob_box_teleop import docking_zone as dock
from rob_box_teleop import proximity_guard_node as guard

from .test_floor_points import CEILING, CONFIG, LIDAR, MOUNTS, StaticFrames, World, static_tf, stops, subscription, told

#: Сколько роботу ехать от начала координат до станции и сколько от стоящего робота до стены, м.
WAY = 0.7
TO_WALL = 0.13
REAR = -0.3036
WALL = (-WAY + REAR - TO_WALL - 0.1, -WAY + REAR - TO_WALL, -2.0, 2.0, CEILING)
#: Станция уходит под робота; дальномеры у пола её видят, лидар — нет.
STATION = (WALL[1], -WAY + 0.103, -0.10, 0.10, 0.098)


def person(near):
    """Нога сбоку от станции, в ``near`` м от стены: её видят и лидар, и дальномеры."""
    return (WALL[1] + near, WALL[1] + near + 0.1, 0.12, 0.22, 1.7)


class Frames(StaticFrames):
    """``tf2_ros.Buffer``: звенья из ``/tf_static`` и место робота ``odom`` — его x, y и курс в ``icp_odom``."""

    odom = None

    def lookup_transform(self, target, source, when, timeout=None):
        if source != "icp_odom" or Frames.odom is None:
            return super().lookup_transform(target, source, when, timeout)
        x, y, yaw = Frames.odom
        cos, sin = math.cos(yaw), math.sin(yaw)
        translation = types.SimpleNamespace(x=-x * cos - y * sin, y=x * sin - y * cos, z=0.0)
        return types.SimpleNamespace(
            transform=types.SimpleNamespace(translation=translation, rotation=quaternion(-yaw))
        )


def quaternion(yaw):
    return types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))


class Docking(World):
    """Заезд: что говорит сервер — в ``state`` (``None`` — молчит) и ``berth``, где робот на самом деле — в TF."""

    def __init__(self, node, sensors, *things):
        self.state = dock.CONTROLLING
        self.berth = (-WAY, 0.0, math.pi)
        self.goal = 1
        self.tf_runs = True
        super().__init__(node, list(MOUNTS)[:sensors], things)
        self.axis += (node.body.rotation_center_x, 0.0)  # начало координат робота — в нуле мира

    def place(self, *things):
        """Вокруг стена, станция и ``things``. Касанием станция не считается: робот встаёт над ней."""
        super().place(WALL, *things)
        self.boxes = (*self.boxes, STATION)

    def left(self):
        """Сколько роботу осталось до места стоянки, м."""
        return float(self._base()[0]) + WAY

    def _look(self):
        super()._look()
        if self.tf_runs:
            Frames.odom = (*self._base()[:2], self.yaw)
        if self.state is not None:
            goal = types.SimpleNamespace(uuid=bytes([self.goal] * 16))
            feedback = types.SimpleNamespace(goal_id=goal, feedback=types.SimpleNamespace(state=self.state))
            subscription(self.node, dock.FEEDBACK_TOPIC)(feedback)
        if self.state is not None and self.berth is not None:
            x, y, yaw = self.berth
            pose = types.SimpleNamespace(position=types.SimpleNamespace(x=x, y=y, z=0.0), orientation=quaternion(yaw))
            header = types.SimpleNamespace(frame_id="icp_odom")
            subscription(self.node, dock.POSE_TOPIC)(types.SimpleNamespace(header=header, pose=pose))


@pytest.fixture
def docking(node_params, monkeypatch):
    """Робот в ``WAY`` м перед станцией; постоял — сканы идут, сервер уже секунду ведёт."""

    def started(sensors=0, *things, **server):
        monkeypatch.setenv("TOF_SENSORS", str(sensors))
        monkeypatch.setattr(sys.modules["tf2_ros"], "Buffer", Frames)
        monkeypatch.setattr(Frames, "odom", None)
        node_params["footprint_file"] = str(CONFIG / "nav2" / "nav2_params.yaml")
        node_params["twist_mux_file"] = str(CONFIG / "twist_mux" / "twist_mux.yaml")
        node = guard.ProximityGuardNode()
        node.clock = 1000.0
        node._now = lambda: node.clock
        subscription(node, "/tf_static")(static_tf(MOUNTS))
        node._mount = LIDAR
        made = Docking(node, sensors, *things)
        for name, value in server.items():
            setattr(made, name, value)
        made.run(1.0)
        return made

    return started


def said(ride, about):
    return told(ride.node, "info", about) + told(ride.node, "warning", about)


# -- заезд -----------------------------------------------------------------------------------------------


@pytest.mark.parametrize("sensors", [0, 4])
@pytest.mark.parametrize("speed", [0.05, 0.15])
def test_robot_docks_at_the_wall_without_a_stop(docking, sensors, speed):
    ride = docking(sensors)
    assert ride.run(WAY / speed, -speed) == pytest.approx(TO_WALL, abs=0.015)
    assert ride.left() == pytest.approx(0.0, abs=0.015)
    assert stops(ride.node) == []
    (line,) = said(ride, "место стоянки в")
    assert "место стоянки в 0.70 м позади" in line


@pytest.mark.parametrize("sensors", [0, 4])
def test_without_the_server_the_wall_stops_the_robot_as_before(docking, sensors):
    ride = docking(sensors, state=None)
    assert ride.run(WAY / 0.15 + 3.0, -0.15) > 0.15
    assert ride.node.tracker.stopping


@pytest.mark.parametrize("yaw", [math.pi, math.pi - 0.1, -math.pi + 0.1, 0.0, -0.1])
def test_station_course_may_look_at_the_station_or_away_from_it(docking, yaw):
    ride = docking(berth=(-WAY, 0.0, yaw))
    ride.run(WAY / 0.15, -0.15)
    assert stops(ride.node) == [] and ride.left() < 0.015


def test_robot_comes_from_the_side_and_at_an_angle(docking):
    """Сервер подводит робота дугой: перед станцией он сбоку и под углом, стена у него тоже под углом."""
    ride = docking()
    ride.axis += (0.0, -0.10)
    ride.yaw = -0.25
    ride.run(0.5)
    ride.run(WAY / 0.15, -0.15, 0.25 * 0.15 / WAY)
    assert stops(ride.node) == [] and ride.left() < 0.05


# -- когда режима нет ------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    "server, why",
    [
        ({"state": 1}, None),  # едет к станции по карте
        ({"state": 2}, None),  # ищет станцию или отъезжает для новой попытки
        ({"state": 5}, None),
        ({"berth": None}, "место стоянки не устоялось"),
        ({"tf_runs": False}, "нет TF base_footprint ← icp_odom"),
        ({"berth": (0.4, 0.0, math.pi)}, "место стоянки не позади (+0.40 +0.00 м, +0°)"),
        ({"berth": (-WAY, 0.5, math.pi)}, "место стоянки не позади (-0.70 +0.50 м, +0°)"),
        ({"berth": (-WAY, 0.0, math.pi / 4)}, "место стоянки не позади (-0.70 +0.00 м, +45°)"),
    ],
)
def test_wall_is_an_obstacle_again_when_the_server_does_not_lead_to_a_station_behind(docking, server, why):
    ride = docking(**server)
    assert ride.run(WAY / 0.15 + 3.0, -0.15) > 0.15
    assert ride.node.tracker.stopping
    assert said(ride, "позади, стена и станция") == []
    assert why is None or any(why in line for line in told(ride.node, "warning", "стыковка"))


def test_server_gone_silent_halfway(docking):
    """Последний отклик — в 0.19 м от стены; за секунду робот проедет ещё 0.10 и встанет."""
    ride = docking()
    ride.run((WAY + TO_WALL - 0.19) / 0.1, -0.1)
    assert stops(ride.node) == []
    ride.state = None
    assert ride.run(5.0, -0.1) > 0.05
    assert ride.node.tracker.stopping


def test_somebody_else_drives_faster_than_the_server(docking):
    ride = docking()
    assert ride.run(5.0, -0.3) > 0.1
    assert ride.node.tracker.stopping
    assert told(ride.node, "warning", "робот едет быстрее, чем водит сервер")


def test_robot_that_has_passed_the_station_stops_before_the_wall(docking):
    ride = docking()
    assert ride.run(WAY / 0.1 + 5.0, -0.1) > 0.04
    assert ride.node.tracker.stopping and ride.left() < -dock.Rules.past_m


# -- ошибка места стены не прячет ------------------------------------------------------------------------


def test_station_thought_to_be_inside_the_wall_does_not_hide_the_wall(docking):
    ride = docking(berth=(-WAY - TO_WALL - 0.1, 0.0, math.pi))
    assert ride.run(WAY / 0.15 + 3.0, -0.15) > 0.15
    assert ride.node.tracker.stopping


def test_frozen_tf_stops_the_robot_earlier_not_later(docking):
    ride = docking()
    ride.tf_runs = False
    assert ride.run(WAY / 0.15 + 3.0, -0.15) > 0.15
    assert ride.node.tracker.stopping


def test_station_that_has_jumped_is_trusted_only_after_it_has_stood_still(docking):
    """Скачок в 0.05 м от станции: полсекунды стена — преграда, робот встаёт, потом доезжает."""
    ride = docking()
    ride.run((WAY - 0.05) / 0.1, -0.1)
    assert stops(ride.node) == []
    ride.berth = (-WAY - 0.02, 0.11, math.pi)
    ride.run(0.3, -0.1)
    assert ride.node.tracker.stopping
    ride.run(2.0, -0.05)
    assert not ride.node.tracker.stopping and ride.left() < 0.02


def test_station_of_the_previous_ride_is_forgotten(docking):
    ride = docking(sensors=0)
    ride.goal, ride.berth = 2, None
    assert ride.run(WAY / 0.15 + 3.0, -0.15) > 0.15
    assert ride.node.tracker.stopping


# -- что ближе стены -------------------------------------------------------------------------------------


@pytest.mark.parametrize("sensors", [0, 4])
def test_leg_before_the_station_stops_the_robot_and_lets_it_go_on(docking, sensors):
    ride = docking(sensors, person(TO_WALL + 0.05))
    assert ride.run(WAY / 0.1 + 5.0, -0.1) > 0.15
    assert ride.node.tracker.stopping
    ride.place()
    ride.run(6.0, -0.1)
    assert ride.left() < 0.02


def test_leg_between_the_wall_and_the_standing_robot_is_out_of_reach(docking):
    ride = docking(0, person(0.0))
    ride.run(WAY / 0.1, -0.1)
    assert stops(ride.node) == [] and ride.left() < 0.02


def test_cat_on_the_station_stops_the_robot(docking):
    """Кот лежит на станции: лидар его не видит, дальномеры — да, и он выше станции."""
    cat = (-WAY - 0.1, -WAY + 0.1, -0.08, 0.08, 0.25)
    ride = docking(4, cat)
    assert ride.run(WAY / 0.1 + 3.0, -0.1) > 0.05
    assert ride.node.tracker.stopping
    assert " у пола, лидар её не видит" in stops(ride.node)[0]


# -- стоянка и съезд -------------------------------------------------------------------------------------


@pytest.mark.parametrize("sensors", [0, 4])
def test_nothing_holds_the_robot_on_the_station_and_on_the_way_out(docking, sensors):
    ride = docking(sensors)
    ride.run(WAY / 0.1, -0.1)
    ride.state = dock.WAIT_FOR_CHARGE
    ride.run(3.0)
    ride.state = None  # заряд пошёл, сервер закончил
    ride.run(5.0)
    assert not ride.node.tracker.stopping
    ride.run(4.0, 0.15)
    assert stops(ride.node) == [] and ride.left() > 0.5


def test_tf_is_listened_to_only_while_the_server_works(docking):
    listener = sys.modules["tf2_ros"].TransformListener
    before = listener.call_count
    ride = docking(state=None)
    assert ride.node.dock._listener is None
    at_start = listener.call_count - before
    ride.state = dock.PERCEPTION
    ride.run(2.0)
    assert ride.node.dock._listener is not None and listener.call_count - before == at_start + 1
    ride.state = None
    ride.run(2.0)
    assert ride.node.dock._listener is None
    assert said(ride, "сервер стыковки робота не ведёт") == []  # он и не вёл


# -- включение -------------------------------------------------------------------------------------------


def test_mode_can_be_switched_off(node_params, docking):
    node_params["docking_zone"] = False
    ride = docking(state=None)
    assert ride.node.dock is None
    assert dock.FEEDBACK_TOPIC not in dict(ride.node.subscriptions)


def test_guard_works_without_nav2_messages(monkeypatch):
    monkeypatch.setitem(sys.modules, "nav2_msgs.action", None)
    node = types.SimpleNamespace(get_logger=lambda: types.SimpleNamespace(info=lines.append))
    lines = []
    assert dock.connect(node, "base_footprint", None) is None
    assert "режима стыковки нет" in lines[0]


# -- геометрия -------------------------------------------------------------------------------------------


def test_line_is_drawn_from_the_standing_robot(docking):
    body, rules = docking().node.body, dock.Rules()
    berth = dock.Berth(-0.5, 0.1, math.radians(10.0))
    behind = body.x_min - rules.line_m
    side = body.y_max + rules.side_m
    past, before = behind - 0.01, behind + 0.01
    standing = np.array([(past, 0.0), (before, 0.0), (past, side - 0.01), (past, side + 0.01)])
    cos, sin = math.cos(berth.yaw), math.sin(berth.yaw)
    seen_now = standing @ np.array([[cos, sin], [-sin, cos]]) + (berth.x, berth.y)
    assert dock.beyond_the_line(body, berth, seen_now, rules).tolist() == [True, False, True, False]
