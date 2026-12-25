"""Нода слоя карты на живом rclpy: сетка из сообщения и дорога от тем до файла (ADR-0169, #4369).

Нужен ROS 2 с ``rtabmap_msgs`` и собранным ``rob_box_perception_msgs``, а с ``rmw_zenoh_cpp`` — ещё и запущенный
роутер.
"""

from __future__ import annotations

import json
import signal
import sqlite3
import subprocess
import sys
import time
from contextlib import closing

import pytest

rclpy = pytest.importorskip("rclpy")
Info = pytest.importorskip("rtabmap_msgs.msg").Info

from geometry_msgs.msg import PoseWithCovarianceStamped  # noqa: E402
from nav_msgs.msg import OccupancyGrid  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from rclpy.time import Time  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from rob_box_nav_common import localization_guard_status, map_layer_status  # noqa: E402
from rob_box_perception.camera_frame import CameraFrame, Detection, Place, payload  # noqa: E402
from rob_box_perception.map_layer import portraits  # noqa: E402
from rob_box_perception.map_layer_node import grid_view  # noqa: E402
from rob_box_perception_msgs.srv import MapItemPhoto, RenameMapItem  # noqa: E402

COUCH = Detection("couch", center_px=640.0, width_px=400.0, place=Place(2.0, 0.0, distance_m=2.0, depth_m=2.0))
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
FRAME_SEC = 0.2
JPEG = b"\xff\xd8 couch \xff\xd9"
#: Часы мира быстрее настоящих: до первого Предмета ноде нужно секунд пятнадцать — покой после привязки и второй ракурс.
SPEED = 8.0
PATIENCE_SEC = 60.0


def _grid(width: int, height: int, resolution: float, corner: tuple, cells: list) -> OccupancyGrid:
    grid = OccupancyGrid(data=cells)
    grid.info.width, grid.info.height, grid.info.resolution = width, height, resolution
    grid.info.origin.position.x, grid.info.origin.position.y = corner
    return grid


def test_cells_stand_where_the_map_put_them():
    """Три клетки по x и две по y от угла (−1, 2)."""
    grid = grid_view(_grid(3, 2, 0.5, (-1.0, 2.0), [0, 0, 100, 0, -1, 0]))
    free = [[grid.is_free(x, y, occupied_from=50) for x in (-0.75, -0.25, 0.25)] for y in (2.25, 2.75)]
    assert free == [[True, True, False], [True, False, True]]


class World:
    """Всё, что слышит нода: часы, узел rtabmap, сторож локализации и камера, перед которой стоит диван."""

    def __init__(self) -> None:
        self.context = rclpy.Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node("rtabmap", namespace="/rtabmap", context=self.context)
        self.node.declare_parameter("Mem/IncrementalMemory", "false")
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.publishers = {}
        self.heard = []
        self.node.create_subscription(
            String, "/map_layer/items", lambda message: self.heard.append(json.loads(message.data)), LATCHED
        )
        self.rename = self.node.create_client(RenameMapItem, map_layer_status.RENAME_SERVICE)
        self.photo = self.node.create_client(MapItemPhoto, map_layer_status.PHOTO_SERVICE)
        alive = localization_guard_status.payload(False, "", 0.0, 0.0)
        self.say(localization_guard_status.TOPIC, String(data=alive), LATCHED)
        self.say("/rtabmap/map", _grid(80, 80, 0.1, (-4.0, -4.0), [0] * 6400), LATCHED)
        self.frames = 0
        self.started = time.monotonic()

    def say(self, topic: str, message, qos=10) -> None:
        if topic not in self.publishers:
            self.publishers[topic] = self.node.create_publisher(type(message), topic, qos)
        self.publishers[topic].publish(message)

    @property
    def now(self) -> float:
        return round(1000.0 + self.frames * FRAME_SEC, 3)

    def next_frame(self) -> None:
        """Обновление узла карты и кадр: диван видно то с одного места, то с другого."""
        self.frames += 1
        now = self.now
        self.say("/clock", Clock(clock=Time(seconds=now).to_msg()))
        pose = [f"Loop/{one}_{part}" for one in ("MapToBase", "MapToOdom") for part in ("x/m", "y/m", "yaw/deg")]
        info = Info(stats_keys=[*pose, "Odometry/Distance/m"], stats_values=[0.0] * 7)
        info.header.stamp = Time(seconds=now).to_msg()
        self.say("/rtabmap/info", info)
        camera = (0.0, 0.0, 0.0) if self.frames % 10 else (0.0, 1.0, -0.4)
        self.say("/perception/frames", String(data=payload(CameraFrame(now, 1280, camera, "ok", (COUCH,)))))
        next_at = self.started + self.frames * FRAME_SEC / SPEED
        while time.monotonic() < next_at:
            self.executor.spin_once(timeout_sec=max(0.0, next_at - time.monotonic()))

    def close(self) -> None:
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)


@pytest.fixture
def world():
    world = World()
    yield world
    world.close()


@pytest.fixture
def map_layer(tmp_path):
    """Нода отдельным процессом, как на роботе; карта у неё — ``home``."""
    with closing(sqlite3.connect(tmp_path / "home.db")) as connection, connection:
        connection.execute("CREATE TABLE Node (id INTEGER, stamp FLOAT)")
        connection.execute("INSERT INTO Node VALUES (1, 1797957123.5)")
    parameters = {
        "use_sim_time": "true",
        "maps_root": tmp_path,
        "maps_state": tmp_path / ".active_db",
        "default_db": tmp_path / "home.db",
        "layer_root": tmp_path / "layer",
    }
    arguments = [word for name, value in parameters.items() for word in ("-p", f"{name}:={value}")]
    process = subprocess.Popen([sys.executable, "-m", "rob_box_perception.map_layer_node", "--ros-args", *arguments])
    yield process
    process.kill()
    process.wait()


def test_couch_goes_from_the_topics_to_the_file(world, map_layer, tmp_path):
    """Диван запишется, только если дошла каждая тема, rtabmap ответил о режиме, а часы у всех одни."""
    deadline = time.monotonic() + PATIENCE_SEC

    def wait_until(seen) -> dict:
        while not (world.heard and seen(world.heard[-1])):
            assert map_layer.poll() is None and time.monotonic() < deadline, world.heard
            world.next_frame()
        return world.heard[-1]

    def ask(client, request):
        assert client.wait_for_service(PATIENCE_SEC)
        answer = client.call_async(request)
        wait_until(lambda _message: answer.done())
        return answer.result()

    told = wait_until(lambda message: message["items"])
    assert (told["map"], told["collecting"], told["why"]) == ("home", True, "")
    (couch,) = told["items"]
    assert (couch["class_name"], couch["x"], couch["y"]) == ("couch", 2.0, 0.0)

    renamed = ask(world.rename, RenameMapItem.Request(class_name="couch", nickname="Барсик"))
    assert (renamed.ok, renamed.item_id) == (True, couch["item_id"]), renamed.message
    told = wait_until(lambda message: message["items"][0]["portrait"]["nickname"])
    assert told["items"][0]["portrait"]["nickname"] == "Барсик"

    wanted = MapItemPhoto.Request(item_id=couch["item_id"])
    refused = ask(world.photo, wanted)
    assert (refused.ok, bytes(refused.jpeg)) == (False, b"")
    assert refused.message == "Снимка нет: вблизи я этот предмет ещё не рассмотрел"
    described = portraits.Answer(couch["item_id"], world.now, portraits.YES, ("рыжая обивка",), photo=JPEG)
    world.say(portraits.TOPIC, String(data=portraits.payload(described)))
    wait_until(lambda message: message["items"][0]["portrait"]["features"])
    shown = ask(world.photo, wanted)
    assert (shown.ok, shown.message, bytes(shown.jpeg)) == (True, "", JPEG)

    world.say("/rtabmap/initialpose", PoseWithCovarianceStamped())
    told = wait_until(lambda message: not message["collecting"])
    assert [item["item_id"] for item in told["items"]] == [couch["item_id"]]

    map_layer.send_signal(signal.SIGINT)
    assert map_layer.wait(PATIENCE_SEC) == 0
    layer = tmp_path / "layer"
    files = sorted(path.relative_to(layer).as_posix() for path in layer.rglob("*") if path.is_file())
    assert files == ["home.1797957123500.json", f"home.1797957123500/{couch['item_id']}.jpg"]
