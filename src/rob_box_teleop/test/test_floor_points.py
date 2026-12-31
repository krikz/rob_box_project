"""Дальномеры у пола в стороже близости (#6972): езда на то, чего лидар не видит, правила памяти, журнал.

Узел настоящий, на заглушках rclpy (conftest). Вокруг него — модель: коробки на полу (человек — тоже: ботинок и
голень), дальномеры 8×8 на местах из rob_box.xacro, лидар на 0.56 м, робот с пределами diff_drive_controller. Задержки
взяты худшие: кадр дальномера доходит до сторожа через 0.2 с после съёмки, а штамп у него на 0.1 с позже неё (его
ставит мост платы, приняв кадр); скан идёт 0.1 с, стоп до колёс — 0.07 с.
"""

import math
import sys
import types
from pathlib import Path

import numpy as np
import pytest

from rob_box_nav_common import tof_zones as zones

from rob_box_teleop import proximity as px
from rob_box_teleop import proximity_guard_node as guard

CONFIG = Path(__file__).resolve().parents[3] / "docker" / "main" / "config"
TICK = 0.05
LIDAR = px.Mount(-0.171, 0.0, 0.0)
LIDAR_HEIGHT = 0.56
PITCH = math.radians(zones.DEFAULT_PITCH_DEG)
#: Звенья дальномеров робота: ``zones.Place`` по имени кадра. Те же числа в rob_box.xacro, сверяет test_sim_tof.py.
MOUNTS = {zones.FRAME_PREFIX + name: zones.PLACES[name] for name in zones.SENSORS[:4]}
CEILING = 2.5
NO_SCAN = np.empty((0, 2))


def turned(points, yaw):
    """Точки ``(n, 3)``, повёрнутые вокруг вертикали."""
    cos, sin = math.cos(yaw), math.sin(yaw)
    return points @ np.array([[cos, sin, 0.0], [-sin, cos, 0.0], [0.0, 0.0, 1.0]])


def tilted(points, pitch):
    """Из осей датчика, наклонённого вниз на ``pitch``, в горизонтальные."""
    cos, sin = math.cos(pitch), math.sin(pitch)
    return points @ np.array([[cos, 0.0, -sin], [0.0, 1.0, 0.0], [sin, 0.0, cos]])


def cast(origin, rays, boxes):
    """Сколько каждый луч пролетит до пола или коробки ``(x0, x1, y0, y1, верх)``, м; ``inf`` — улетел."""
    rays = np.where(rays == 0.0, 1e-9, rays)
    reached = np.where(rays[:, 2] < 0.0, -origin[2] / rays[:, 2], math.inf)
    for x0, x1, y0, y1, top in boxes:
        near, far = (np.array([x0, y0, 0.0]) - origin) / rays, (np.array([x1, y1, top]) - origin) / rays
        enters, leaves = np.minimum(near, far).max(axis=1), np.maximum(near, far).min(axis=1)
        reached = np.where((enters <= leaves) & (enters > 0.0), np.minimum(reached, enters), reached)
    return reached


def cloud(frame, points, stamp):
    """``/tof/points`` датчика ``frame``: ``points`` в его осях, снято в ``stamp``."""
    whole = math.floor(stamp)
    return types.SimpleNamespace(
        header=types.SimpleNamespace(
            frame_id=frame, stamp=types.SimpleNamespace(sec=whole, nanosec=round((stamp - whole) * 1e9))
        ),
        fields=[types.SimpleNamespace(name=axis, offset=4 * place) for place, axis in enumerate("xyz")],
        point_step=12,
        width=len(points),
        height=1,
        data=np.asarray(points, dtype="<f4").tobytes(),
    )


def static_tf(mounts):
    """``/tf_static`` со звеньями дальномеров ``{кадр: Place}`` и с наклоном из rob_box.xacro."""
    transforms = []
    for frame, (x, y, height, yaw) in mounts.items():
        across, up = math.sin(PITCH / 2), math.cos(PITCH / 2)
        side, ahead = math.sin(yaw / 2), math.cos(yaw / 2)
        rotation = types.SimpleNamespace(x=-side * across, y=ahead * across, z=side * up, w=ahead * up)
        translation = types.SimpleNamespace(x=x, y=y, z=height)
        transform = types.SimpleNamespace(translation=translation, rotation=rotation)
        transforms.append(types.SimpleNamespace(child_frame_id=frame, transform=transform))
    return types.SimpleNamespace(transforms=transforms)


class StaticFrames:
    """``tf2_ros.Buffer``, в котором лежит только то, что пришло в ``/tf_static``: «звено → base_footprint»."""

    def __init__(self):
        self.known = {}

    def set_transform_static(self, transform, authority):
        self.known[transform.child_frame_id] = transform

    def lookup_transform(self, target, source, when, timeout=None):
        if source not in self.known:
            raise sys.modules["tf2_ros"].LookupException(f"нет {source}")
        return self.known[source]


def twist(v, w=0.0):
    return types.SimpleNamespace(linear=types.SimpleNamespace(x=v), angular=types.SimpleNamespace(z=w))


def odom(v, w=0.0):
    return types.SimpleNamespace(twist=types.SimpleNamespace(twist=twist(v, w)))


def subscription(node, topic):
    return dict(node.subscriptions)[topic]


def told(node, level, about):
    """Строки журнала сторожа уровня ``level``, в которых есть ``about``."""
    return [call.args[0] for call in getattr(node.get_logger(), level).call_args_list if about in call.args[0]]


@pytest.fixture
def guard_with(node_params, monkeypatch):
    """Сторож с ``TOF_SENSORS`` = первому аргументу; звенья дальномеров ``mounts`` ему уже пришли."""

    def started(setting, mounts=MOUNTS):
        monkeypatch.setenv("TOF_SENSORS", str(setting))
        monkeypatch.setattr(sys.modules["tf2_ros"], "Buffer", StaticFrames)
        node_params["footprint_file"] = str(CONFIG / "nav2" / "nav2_params.yaml")
        node_params["twist_mux_file"] = str(CONFIG / "twist_mux" / "twist_mux.yaml")
        node = guard.ProximityGuardNode()
        node.clock = 1000.0
        node._now = lambda: node.clock
        subscription(node, "/tf_static")(static_tf(mounts))
        node._mount = LIDAR
        return node

    return started


# -- езда ------------------------------------------------------------------------------------------------


class World:
    """Робот с дальномерами ``frames`` среди коробок: ``run`` ведёт его по команде, сторож решает каждый такт."""

    def __init__(self, node, frames, boxes):
        self.node = node
        self.frames = frames
        self.place(*boxes)
        self.axis, self.yaw = np.zeros(2), 0.0  # ось разворота в мире и курс
        self.v = self.w = 0.0
        self._ticks = 0
        self._stopped_since = None
        self._on_the_way = []
        self._noise = np.random.default_rng(6972)
        self._floor = zones.FloorFilter()

    def place(self, *boxes):
        """Теперь вокруг робота стоит это."""
        self.boxes = boxes
        self.edges = np.vstack([self._edge(*box) for box in boxes])

    def run(self, seconds, v=0.0, w=0.0):
        """``seconds`` секунд команды ``(v, w)``; на сколько метров корпус подошёл к коробкам, 0 — касание."""
        closest = math.inf
        for _ in range(round(seconds / TICK)):
            self._roll(v, w)
            self.node.clock += TICK
            self._look()
            subscription(self.node, "cmd_vel")(twist(v, w))
            self.node._on_odom(odom(self.v, self.w))
            self.node._on_tick()
            if not self.node.tracker.stopping:
                self._stopped_since = None
            elif self._stopped_since is None:
                self._stopped_since = self.node.clock
            closest = min(closest, self._gap())
        return float(closest)

    def _gap(self):
        body = self.node.body
        x, y = self._seen_from_robot(self.edges)[:, :2].T
        along = np.maximum(0.0, np.maximum(body.x_min - x, x - body.x_max))
        across = np.maximum(0.0, np.maximum(body.y_min - y, y - body.y_max))
        return np.hypot(along, across).min()

    @staticmethod
    def _edge(x0, x1, y0, y1, _top):
        along, across = np.arange(x0, x1 + 0.005, 0.01), np.arange(y0, y1 + 0.005, 0.01)
        return [(x, y, 0.0) for x in along for y in (y0, y1)] + [(x, y, 0.0) for x in (x0, x1) for y in across]

    def _base(self):
        ahead = np.array([math.cos(self.yaw), math.sin(self.yaw)])
        return np.append(self.axis - self.node.body.rotation_center_x * ahead, 0.0)

    def _seen_from_robot(self, points):
        return turned(points - self._base(), -self.yaw)

    def _roll(self, v, w):
        for part in range(5):
            when = self.node.clock + part * TICK / 5
            if self._stopped_since is not None and when >= self._stopped_since + 0.07:
                v = w = 0.0
            self.v += max(-0.01, min(0.01, v - self.v))
            self.w += max(-0.03, min(0.03, w - self.w))
            self.yaw += self.w * 0.01
            self.axis += self.v * 0.01 * np.array([math.cos(self.yaw), math.sin(self.yaw)])

    def _look(self):
        now = self.node.clock
        for frame in self.frames[self._ticks % len(MOUNTS) :][:1]:
            self._send(0.2, subscription(self.node, zones.POINTS_TOPIC), cloud(frame, self._frame(frame), now + 0.1))
        if self._ticks % 2 == 0:
            self._send(0.1, self.node._on_scan, self._scan())
        self._ticks += 1
        for when, take, message in [item for item in self._on_the_way if item[0] <= now + 1e-6]:
            take(message)
            self._on_the_way.remove((when, take, message))

    def _send(self, late, take, message):
        self._on_the_way.append((self.node.clock + late, take, message))

    def _frame(self, frame):
        x, y, height, yaw = MOUNTS[frame]
        origin = self._base() + turned(np.array([[x, y, height]]), self.yaw)[0]
        half = zones.ZONE_RAD / 2
        reached = [
            cast(origin, turned(tilted(zones.zone_directions(up, aside), PITCH), self.yaw + yaw), self.boxes)
            for up in (-half, 0.0, half)
            for aside in (-half, 0.0, half)
        ]
        distances = np.min(reached, axis=0)
        distances = np.where(distances > zones.DEFAULT_RANGE_M, math.inf, distances)
        distances = distances + self._noise.normal(0.0, 0.02, len(distances))
        sensor = frame.removeprefix(zones.FRAME_PREFIX)
        return self._floor.split(sensor, self.node.clock, distances)[0]

    def _scan(self):
        angles = np.arange(720) * math.tau / 720 - math.pi
        rays = np.column_stack((np.cos(angles), np.sin(angles), np.zeros(720)))
        origin = self._base() + turned(np.array([[LIDAR.x, LIDAR.y, LIDAR_HEIGHT]]), self.yaw)[0]
        return types.SimpleNamespace(
            header=types.SimpleNamespace(frame_id="laser"),
            ranges=cast(origin, turned(rays, self.yaw), self.boxes),
            angle_min=-math.pi,
            angle_increment=math.tau / 720,
            range_min=0.15,
            range_max=12.0,
        )


@pytest.fixture
def world(guard_with):
    """Робот с первыми ``sensors`` дальномерами среди ``boxes``; постоял полсекунды — первый скан уже пришёл."""

    def placed(sensors, *boxes):
        made = World(guard_with(sensors), list(MOUNTS)[:sensors], boxes)
        made.run(0.5)
        return made

    return placed


def box(size, near):
    """Кубик со стороной ``size`` посреди пути, передняя грань на ``near`` м от начала координат."""
    return (near, near + size, -size / 2, size / 2, size)


def leg(toe, across=0.0):
    """Нога человека лицом к роботу: ботинок носком на ``toe`` м от начала координат и голень, видная лидару."""
    sides = across - 0.05, across + 0.05
    return (toe, toe + 0.28, *sides, 0.10), (toe + 0.16, toe + 0.27, *sides, 1.7)


def stops(node):
    return [line for line in told(node, "warning", "🛡️ зона ") if "→ stop" in line]


@pytest.mark.parametrize(
    "size, speed", [(0.07, 0.8), (0.10, 0.15), (0.10, 0.5), (0.10, 0.8), (0.15, 1.0), (0.30, 0.15), (0.30, 1.0)]
)
def test_robot_stops_before_a_box_and_stays_there_while_the_command_pushes(world, size, speed):
    ride = world(4, box(size, 1.6))
    assert ride.run(1.3 / speed + 6.0, speed) > 0.05
    assert ride.node.tracker.stopping
    (line,) = stops(ride.node)
    assert " у пола, лидар её не видит; v=" in line


@pytest.mark.parametrize("side", [1, -1])
def test_box_at_the_inner_side_of_a_turn_is_not_run_over(world, side):
    """Ради этого датчики развёрнуты наружу: с курсом прямо вперёд робот задевает ящик у внутреннего борта."""
    ride = world(4, box(0.10, 30.0))
    radius, from_the_centre = 1.8, 1.8 - 0.26
    x = ride.node.body.rotation_center_x + from_the_centre * math.sin(0.75)
    y = side * (radius - from_the_centre * math.cos(0.75))
    ride.place((x - 0.05, x + 0.05, y - 0.05, y + 0.05, 0.10))
    assert ride.run(9.0, 0.3, side * 0.3 / radius) > 0.02
    assert ride.node.tracker.stopping


def test_without_rangefinders_the_same_box_is_run_over(world):
    ride = world(0, box(0.10, 1.6))
    assert ride.run(1.3 / 0.5 + 1.0, 0.5) == 0.0
    assert stops(ride.node) == []


@pytest.mark.parametrize("sensors, run_over", [(2, True), (4, False)])
def test_driving_back_is_covered_by_the_rear_pair(world, sensors, run_over):
    ride = world(sensors, (-1.1, -1.0, -0.05, 0.05, 0.10))
    assert (ride.run(0.7 / 0.15 + 3.0, -0.15) == 0.0) is run_over


@pytest.mark.parametrize("pause", [3.0, 8.0])
def test_box_the_robot_has_stood_at_is_not_run_over(world, pause):
    """Подъехал на 0.35 м — стопа ещё нет, а ящик уже в клине между датчиками; постоял и поехал дальше."""
    ride = world(4, box(0.10, 1.2))
    assert 0.3 < ride.run(1.85, 0.3) and ride.run(pause) < 0.4
    assert ride.run(5.0, 0.2) > 0.05
    assert ride.node.tracker.stopping


def test_box_is_not_forgotten_however_long_the_command_pushes(world):
    ride = world(4, box(0.10, 1.2))
    ride.run(4.0, 0.3)
    assert ride.node.tracker.stopping
    ride.node.clock += 60.0  # минута в стопе, кадров и сканов не было
    assert ride.run(2.0, 0.3) > 0.05


def test_narrow_thing_is_not_forgotten_on_the_slowest_way(world):
    """Ножка в 3 см посередине уходит в клин за полметра до корпуса: на 0.05 м/с до неё ещё десять секунд."""
    ride = world(4, (1.05, 1.08, -0.015, 0.015, 0.10))
    assert ride.run(17.0, 0.05) > 0.05
    assert ride.node.tracker.stopping


def test_robot_goes_on_when_the_person_it_stopped_for_has_left(world):
    """Ботинок посередине остался бы в памяти клина, и робот стоял бы, пока держится команда."""
    wall = (4.0, 4.1, -2.0, 2.0, CEILING)
    ride = world(4, wall, *leg(1.2, -0.09), *leg(1.2, 0.09))
    assert ride.run(12.0, 0.3) > 0.05
    assert ride.node.tracker.stopping
    ride.place(wall)
    ride.run(4.0, 0.3)
    assert ride.axis[0] > 1.0


@pytest.mark.parametrize("sensors", [0, 4])
def test_door_is_passed_as_with_the_lidar_alone(world, sensors):
    """Проём 0.79 м: до косяков по 9 см, а зона дальномера на полуметре гуляет на ±2.5 см."""
    ride = world(sensors, (1.0, 1.1, 0.395, 2.0, CEILING), (1.0, 1.1, -2.0, -0.395, CEILING))
    assert ride.run(1.6 / 0.3 + 0.5, 0.3) == pytest.approx(0.0925, abs=0.001)
    assert stops(ride.node) == [] and ride.axis[0] > 1.5


def test_wall_stop_is_the_one_of_the_lidar(world):
    """Стену видят и те и другие: дальномеры грубее, решать по ним незачем."""
    alone, together = world(0, (1.6, 1.7, -2.0, 2.0, CEILING)), world(4, (1.6, 1.7, -2.0, 2.0, CEILING))
    assert together.run(1.3 / 0.5 + 2.0, 0.5) == pytest.approx(alone.run(1.3 / 0.5 + 2.0, 0.5), abs=0.01)
    assert "у пола" not in stops(together.node)[0]


# -- память ----------------------------------------------------------------------------------------------


def show(node, frame, points, late=0.0):
    """Датчик ``frame`` показал препятствия ``points`` — ``(x, y, z)`` от ``base_footprint``, снято ``late`` с назад."""
    x, y, height, yaw = MOUNTS[frame]
    level = turned(np.array(points, dtype=float).reshape(-1, 3) - (x, y, height), -yaw)
    subscription(node, zones.POINTS_TOPIC)(cloud(frame, tilted(level, -PITCH), node.clock - late))


def near(node, after=0.0, vel=(0.0, 0.0), holding=False, scan=NO_SCAN):
    """Точки у пола, какими их возьмёт такт через ``after`` секунд езды на ``vel``."""
    node.clock += after
    return node.floor.near(node.clock, vel, holding, scan)


def points(*rows):
    return pytest.approx(np.array(rows), abs=1e-6)


@pytest.mark.parametrize("frame, x, y", [("tof_front_left", 0.9, 0.3), ("tof_rear_right", -0.8, -0.2)])
def test_point_of_a_sensor_is_placed_by_its_link(guard_with, frame, x, y):
    node = guard_with(4)
    show(node, frame, [(x, y, 0.1)])
    assert near(node) == points((x, y))


def test_sensor_is_believed_about_what_it_sees_now(guard_with):
    """Ноги отошли от бампера — следующий кадр того же датчика их стирает; чужой о них не говорит ничего."""
    node = guard_with(4)
    show(node, "tof_front_left", [(0.5, 0.25, 0.1)])
    near(node)
    show(node, "tof_rear_left", [])
    assert near(node, 0.2) == points((0.5, 0.25))
    show(node, "tof_front_left", [])
    assert len(near(node, 0.2)) == 0


def slipped_into_the_wedge(node, behind=math.inf):
    """Предмет посередине: за секунду хода ушёл в клин между датчиками, 0.2 м до корпуса.

    ``behind`` — на сколько дальше него лидар видит преграду повыше: голень над ботинком, стену за ящиком.
    """
    show(node, "tof_front_left", [(1.1, 0.0, 0.1)])
    near(node, scan=np.array([[1.1 + behind, 0.0]]))
    show(node, "tof_front_left", [], late=-1.0)
    show(node, "tof_front_right", [], late=-1.0)
    return near(node, 1.0, (0.6, 0.0), scan=np.array([[0.5 + behind, 0.0]]))


@pytest.mark.parametrize(
    "vel, seconds",
    [
        ((0.0, 0.0), 20.0),
        ((0.05, 0.0), 8.0),
        ((-0.1, 0.0), 4.0),
        ((0.0, -0.2), 4.0),
        ((0.2, 0.0), 2.0),
        ((0.8, 0.0), 2.0),
    ],
)
def test_box_between_the_sensors_is_remembered_by_the_way_to_it(guard_with, vel, seconds):
    """Секунда из трёх ушла на подъезд. Две оставшиеся на 0.2 м/с и быстрее идут по часам, медленнее — по пути."""
    node = guard_with(4)
    assert slipped_into_the_wedge(node) == points((0.5, 0.0))
    assert len(near(node, seconds - 0.1, vel)) == 1
    assert len(near(node, 0.2, vel)) == 0


def test_box_between_the_sensors_is_not_forgotten_while_the_stop_holds(guard_with):
    """Иначе робот постоял бы у ящика и поехал на него."""
    node = guard_with(4)
    slipped_into_the_wedge(node)
    assert near(node, 100.0, holding=True) == points((0.5, 0.0))
    assert len(near(node, 20.1)) == 0


def test_boot_is_forgotten_a_second_after_the_shin_above_it_has_gone(guard_with):
    """Стоп держится, и по часам точка не стареет; мигнувшая на миг голень — не ушедший человек."""
    node = guard_with(4)
    slipped_into_the_wedge(node, behind=0.4)
    for _ in range(5):
        assert len(near(node, 0.9, holding=True)) == 1
        assert len(near(node, 0.1, holding=True, scan=np.array([[0.9, 0.0]]))) == 1
    assert len(near(node, 0.9, holding=True)) == 1
    assert len(near(node, 0.2, holding=True)) == 0


@pytest.mark.parametrize("behind", [0.5, math.inf])
def test_box_does_not_leave_with_a_passer_by(guard_with, behind):
    """Голени при точке не было, когда её увидели: прохожий постоял у ящика и ушёл, а ящик остался."""
    node = guard_with(4)
    slipped_into_the_wedge(node, behind)
    near(node, 0.5, holding=True, scan=np.array([[0.6, 0.0]]))
    assert len(near(node, 10.0, holding=True)) == 1


def test_low_thing_the_rays_pass_over_is_remembered(guard_with):
    """Порог в 6 см виден не ближе 0.18 м от датчика: у бампера лучи идут выше него."""
    node = guard_with(4)
    show(node, "tof_front_left", [(0.9, 0.17, 0.06)])
    near(node)
    show(node, "tof_front_left", [], late=-0.8)
    assert near(node, 0.8, (0.6, 0.0)) == points((0.42, 0.17))
    show(node, "tof_front_left", [(0.42, 0.17, 0.14)])
    near(node)
    show(node, "tof_front_left", [])
    assert near(node) == points((0.42, 0.17))  # то, что мелькнуло прямо над порогом, его не стёрло


def test_point_back_in_the_view_is_no_longer_a_memory(guard_with):
    """Робот отъехал назад и видит, что посередине уже пусто."""
    node = guard_with(4)
    slipped_into_the_wedge(node)
    show(node, "tof_front_right", [], late=-1.0)
    assert len(near(node, 1.0, (-0.6, 0.0))) == 0


def test_late_frame_is_moved_to_where_the_robot_has_come(guard_with):
    node = guard_with(4)
    show(node, "tof_front_left", [(0.9, 0.3, 0.1)], late=0.4)
    assert near(node, vel=(0.5, 0.0)) == points((0.7, 0.3))
    assert len(near(node, 2.5, (0.5, 0.0))) == 1
    assert len(near(node, 0.2, (0.5, 0.0))) == 0  # три секунды — от съёмки, а не от прихода кадра


def test_view_of_a_late_frame_is_where_the_sensor_was(guard_with):
    """Кадр снят, пока ящик ещё в поле, а дошёл, когда он уже в клине: пустой кадр говорит — ящика нет."""
    node = guard_with(4)
    show(node, "tof_front_left", [(1.1, 0.0, 0.1)])
    near(node)
    show(node, "tof_front_left", [])
    assert len(near(node, 0.8, (0.6, 0.0))) == 0


def test_points_turn_about_the_axis_of_the_wheels(guard_with):
    node = guard_with(4)
    axis = node.body.rotation_center_x
    show(node, "tof_front_left", [(axis + 0.9, 0.25, 0.1)])
    near(node)
    assert axis != 0.0
    assert near(node, 1.0, (0.0, math.pi / 2)) == points((axis + 0.25, -0.9))


def test_arc_of_a_second_is_the_same_as_its_twenty_ticks(guard_with):
    once, ticks = guard_with(4), guard_with(4)
    for node in (once, ticks):
        show(node, "tof_front_left", [(0.9, 0.3, 0.1)])
        near(node)
    for _ in range(20):
        seen = near(ticks, TICK, (0.4, 0.5))
    assert near(once, 1.0, (0.4, 0.5)) == pytest.approx(seen, abs=0.01)


def test_obstacle_the_lidar_sees_too_is_left_to_the_lidar(guard_with):
    node = guard_with(4)
    show(node, "tof_front_left", [(0.9, 0.3, 0.1), (0.9, 0.2, 0.1)])
    (seen,) = near(node, scan=np.array([[0.95, 0.31]]))
    assert seen == pytest.approx((0.9, 0.2), abs=1e-6)
    assert node.floor.saw(tuple(seen)) and not node.floor.saw((seen[0], 0.31))
    show(node, "tof_front_left", [(0.9, 0.3, 0.1)], late=0.4)  # на ходу кадр сличается там, куда робот уже доехал
    assert len(near(node, vel=(0.5, 0.0), scan=np.array([[0.7, 0.3]]))) == 0


def test_reflection_of_the_own_body_does_not_hide_a_box_at_the_bumper(guard_with):
    node = guard_with(4)
    show(node, "tof_front_left", [(0.37, 0.25, 0.1)])
    assert len(near(node, scan=np.array([[node.body.x_max - 0.02, 0.25]]))) == 1
    assert len(near(node, 10.0, holding=True)) == 1  # и голенью при ящике отблеск не считается


def test_bump_the_wheels_roll_over_is_not_an_obstacle(guard_with):
    node = guard_with(4)
    under, over = zones.LOWEST_OBSTACLE_M - 0.01, zones.LOWEST_OBSTACLE_M + 0.01
    show(node, "tof_front_left", [(0.9, 0.3, under), (0.9, 0.2, over)])
    assert near(node) == points((0.9, 0.2))


@pytest.mark.parametrize("trembling, noise", [(0.03, 0.0), (0.0, 0.02)])
def test_thing_on_the_edge_of_the_view_does_not_pile_up_while_the_stop_holds(guard_with, trembling, noise):
    """Каждый кадр ставит его точку заново, а прежняя — то за краем поля (дрожь одометрии), то на шум дальше."""
    node = guard_with(2)
    leftmost = zones.zone_directions()[5 * zones.ZONES - 1 :][:1]
    for turn in range(100):
        points_now = leftmost * (0.6 + noise * (turn % 3))
        subscription(node, zones.POINTS_TOPIC)(cloud("tof_front_left", points_now, node.clock + 0.2))
        seen = near(node, 0.2, (0.0, trembling * (-1) ** turn), holding=True)
    assert len(seen) == 1


def test_clock_that_went_back_starts_the_memory_anew(guard_with):
    """Сим перезапустили — время снова с нуля."""
    node = guard_with(4)
    show(node, "tof_front_left", [(0.9, 0.3, 0.1)])
    near(node)
    assert len(near(node, -900.0)) == 1
    assert len(near(node, 29.0)) == 1
    assert len(near(node, 2.0)) == 0
    assert told(node, "warning", "молчат или отстают")


# -- узел ------------------------------------------------------------------------------------------------


def test_without_odometry_the_points_stay_where_they_are(guard_with):
    """Последние 0.5 м/с завели бы ящик под корпус, хотя робот, может быть, стоит."""
    node = guard_with(4)
    node._on_odom(odom(0.5))
    show(node, "tof_front_left", [(0.9, 0.3, 0.1)])
    for _ in range(40):
        node.clock += TICK
        node._on_tick()
    assert near(node)[0] == pytest.approx((0.9 - 0.5 * guard.STALE_S, 0.3), abs=0.03)


def test_points_go_on_moving_while_the_scan_is_lost(guard_with):
    """Лидар замолчал на ходу: к его возвращению ящик там, куда робот к нему подъехал."""
    node = guard_with(4)
    show(node, "tof_front_left", [(0.9, 0.3, 0.1)])
    for speed in [0.4] * 20 + [0.0]:
        node.clock += TICK
        node._on_odom(odom(speed))
        node._on_tick()
    assert near(node) == points((0.5, 0.3))


def test_new_urdf_moves_the_sensor(guard_with):
    node = guard_with(4)
    show(node, "tof_front_left", [(0.9, 0.3, 0.1)])
    near(node)
    moved = MOUNTS["tof_front_left"]._replace(y=0.25)
    subscription(node, "/tf_static")(static_tf({"tof_front_left": moved}))
    show(node, "tof_front_left", [(0.9, 0.3, 0.1)])
    assert near(node) == points((0.9, 0.4))


def test_sensor_without_a_link_is_skipped_until_the_link_comes(guard_with):
    node = guard_with(4, mounts={})
    show(node, "tof_front_left", [(0.9, 0.3, 0.1)])
    assert len(near(node)) == 0
    assert "tof_front_left: нет TF до base_footprint" in told(node, "warning", "дальномер")[0]
    subscription(node, "/tf_static")(static_tf(MOUNTS))
    show(node, "tof_front_left", [(0.9, 0.3, 0.1)])
    assert len(near(node)) == 1


def feed(node, seconds, *frames, late=0.0):
    """Кадры датчиков ``frames`` пять раз в секунду; сколько точек видел последний такт."""
    for _ in range(round(seconds / 0.2)):
        node.clock += 0.2
        for frame in frames:
            show(node, frame, [(0.9, 0.3, 0.1)], late)
        seen = near(node)
    return len(seen)


def test_silent_sensors_are_one_line_and_their_return_is_another(guard_with):
    node = guard_with(4)
    feed(node, 5.0, *MOUNTS)
    assert told(node, "warning", "дальномер") == []
    feed(node, 5.0, "tof_front_left", "tof_front_right")
    (line,) = told(node, "warning", "дальномер")
    assert "молчат или отстают: tof_rear_left, tof_rear_right — там зона только по лидару" in line
    feed(node, 5.0, *MOUNTS)
    assert told(node, "info", "дальномер")[1:] == ["🛡️ дальномеры у пола снова идут все"]
    assert len(told(node, "warning", "дальномер")) == 1


def test_frame_older_than_a_second_is_as_good_as_none(guard_with):
    """Плата отстала: её точки — уже не то, что вокруг робота."""
    node = guard_with(2)
    assert feed(node, 3.0, *list(MOUNTS)[:2], late=0.9) > 0
    assert feed(node, 25.0, *list(MOUNTS)[:2], late=1.1) == 0
    assert len(told(node, "warning", "молчат или отстают")) == 1


@pytest.mark.parametrize("setting", ["", "0"])
def test_switched_off_rangefinders_are_told_once_and_cost_nothing(guard_with, setting):
    node = guard_with(setting)
    assert node.floor is None and zones.POINTS_TOPIC not in dict(node.subscriptions)
    assert told(node, "info", "дальномер") == [
        "🛡️ дальномеры у пола выключены (TOF_SENSORS): всё ниже луча лидара сторож не видит"
    ]


def test_switched_on_rangefinders_are_told_by_name(guard_with):
    assert told(guard_with(2), "info", "дальномер") == ["🛡️ дальномеры у пола: front_left, front_right — /tof/points"]


def test_unknown_number_of_rangefinders_leaves_the_guard_on_the_lidar(guard_with):
    node = guard_with(3)
    assert node.floor is None
    (line,) = told(node, "error", "дальномер")
    assert "TOF_SENSORS=3" in line and line.endswith("зона только по лидару")
