"""Подписки по требованию на живом rclpy: кто берёт сообщения и чего это стоит узлу (#6925).

Проверяем то, чего не видно на подставных подписках (``test_gaze_depth.py``): исполнитель такую очередь не разбирает,
буфер tf2 отвечает без исполнителя, а настоящий узел собирает из всего этого наблюдение с точкой в ``base_link``.

Запуск (нужен ROS 2):
    python -m pytest src/rob_box_perception/test/unit/test_pull_subscription_6925.py -q --no-cov
"""

from __future__ import annotations

import threading
import time
import types

import pytest

np = pytest.importorskip("numpy")
rclpy = pytest.importorskip("rclpy")
tf2_ros = pytest.importorskip("tf2_ros")

from geometry_msgs.msg import TransformStamped  # noqa: E402
from rclpy.duration import Duration  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from rob_box_perception.gaze import OakDSource  # noqa: E402
from rob_box_perception.utils.pull_subscription import PullQueue, never_called, pull_group  # noqa: E402
from rob_box_perception.utils.pull_tf import PullTfBuffer  # noqa: E402

#: Сколько ждать того, что приходит за десятые доли секунды: запас на загруженный раннер.
PATIENCE = 10.0
W, H = 128, 72
OPTICAL = "camera_color_optical_frame"


@pytest.fixture(scope="module", autouse=True)
def ros():
    started_here = not rclpy.ok()
    if started_here:
        rclpy.init()
    yield
    if started_here:
        rclpy.try_shutdown()


@pytest.fixture
def make_node():
    """Узлы, которые тест создал, снимаются вместе с ним."""
    nodes = []

    def make(name, factory=rclpy.create_node):
        nodes.append(factory(name))
        return nodes[-1]

    yield make
    for node in reversed(nodes):
        node.destroy_node()


@pytest.fixture
def background():
    """Фоновый издатель: ``background(period, step)`` зовёт ``step`` до конца теста."""
    stop = threading.Event()
    threads = []

    def start(period, step):
        def loop():
            while not stop.wait(period):
                step()

        threads.append(threading.Thread(target=loop, daemon=True))
        threads[-1].start()

    yield start
    stop.set()
    for thread in threads:
        thread.join(timeout=2.0)


def _until(question):
    """Спрашивать, пока не ответят."""
    deadline = time.monotonic() + PATIENCE
    while time.monotonic() < deadline:
        answer = question()
        if answer:
            return answer
        time.sleep(0.01)
    raise AssertionError(f"за {PATIENCE:.0f} с ответа нет")


def _pull(node, topic, depth=1):
    return PullQueue(node, node.create_subscription(String, topic, never_called, depth, callback_group=pull_group()))


def _transform(node, parent, child, x=0.0, z=0.0, rotation=(0.0, 0.0, 0.0, 1.0)):
    message = TransformStamped()
    message.header.stamp = node.get_clock().now().to_msg()
    message.header.frame_id = parent
    message.child_frame_id = child
    message.transform.translation.x = x
    message.transform.translation.z = z
    quaternion = message.transform.rotation
    quaternion.x, quaternion.y, quaternion.z, quaternion.w = rotation
    return message


def test_executor_leaves_the_messages_to_the_node(make_node):
    """Таймер узла работает, а сообщение лежит, пока узел его не возьмёт (never_called уронил бы spin)."""
    reader, writer = make_node("pull_reader"), make_node("pull_writer")
    queue = _pull(reader, "/pull_6925/queue")
    publisher = writer.create_publisher(String, "/pull_6925/queue", 10)
    _until(lambda: publisher.get_subscription_count())
    ticks = []
    reader.create_timer(0.01, lambda: ticks.append(1))
    executor = SingleThreadedExecutor()
    executor.add_node(reader)

    for text in ("раз", "два", "три"):
        publisher.publish(String(data=text))
        for _ in range(10):
            executor.spin_once(timeout_sec=0.05)

    assert len(ticks) >= 20
    assert _until(lambda: getattr(queue.newest(), "data", None) == "три")
    assert queue.newest() is None


def test_closed_queue_and_stopped_ros_are_just_empty(make_node):
    reader = make_node("pull_closing")
    queue = _pull(reader, "/pull_6925/closed")
    queue.close()
    queue.close()
    assert queue.take() is None

    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node("pull_shutdown", context=context)
    queue = _pull(node, "/pull_6925/shutdown")
    rclpy.shutdown(context=context)
    assert queue.newest() is None


def test_callback_of_a_pull_subscription_is_an_error():
    with pytest.raises(RuntimeError, match="can_execute"):
        never_called(String(data="разобрал исполнитель"))


def test_tf_arrives_while_the_timer_callback_waits(make_node, background):
    """Исполнитель занят обратным вызовом, а нужная поза ещё не пришла: буфер забирает её из очереди сам."""
    reader, writer = make_node("pull_tf_reader"), make_node("pull_tf_writer")
    static = tf2_ros.StaticTransformBroadcaster(writer)
    static.sendTransform(_transform(writer, "base_link", OPTICAL, z=0.46))  # раньше, чем появился буфер
    dynamic = tf2_ros.TransformBroadcaster(writer)
    background(0.02, lambda: dynamic.sendTransform(_transform(writer, "map", "base_link", x=3.0)))
    buffer = PullTfBuffer(reader)
    answers = []

    def ask():
        now = reader.get_clock().now()
        answers.append(buffer.lookup_transform("map", OPTICAL, now, timeout=Duration(seconds=PATIENCE)))

    reader.create_timer(0.05, ask)
    executor = SingleThreadedExecutor()
    executor.add_node(reader)
    _until(lambda: executor.spin_once(timeout_sec=0.1) or answers)

    translation = answers[0].transform.translation
    assert (translation.x, translation.z) == (pytest.approx(3.0), pytest.approx(0.46))
    assert not buffer.can_transform("map", "nowhere", rclpy.time.Time())


def test_node_builds_an_observation_from_the_queues(make_node, background):
    """Кадр, глубина и /tf ждут в очередях, узел раз в полсекунды собирает из них наблюдение."""
    pytest.importorskip("cv2")
    messages = pytest.importorskip("rob_box_perception_msgs.msg")
    from rob_box_perception import vision_hailo_node as node_module

    camera = make_node("pull_camera")
    color = camera.create_publisher(Image, OakDSource.topic, 10)
    depth = camera.create_publisher(Image, OakDSource.depth_topic, 10)
    info = camera.create_publisher(CameraInfo, OakDSource.camera_info_topic, 10)
    static = tf2_ros.StaticTransformBroadcaster(camera)
    static.sendTransform(_transform(camera, "base_link", OPTICAL, x=-0.116, z=0.46, rotation=(-0.5, 0.5, -0.5, 0.5)))
    stamps = []

    def shoot():
        """Как у OAK-D: сначала глубина, следом её кадр."""
        now = camera.get_clock().now().to_msg()
        stamps.append(now.sec + now.nanosec * 1e-9)
        image = Image(height=H, width=W, encoding="16UC1", step=W * 2)
        image.header.stamp, image.header.frame_id = now, OPTICAL
        image.data = np.full((H, W), 2000, dtype="<u2").tobytes()
        depth.publish(image)
        lens = CameraInfo(height=H, width=W, k=[100.0, 0.0, W / 2.0, 0.0, 100.0, H / 2.0, 0.0, 0.0, 1.0])
        lens.header.stamp, lens.header.frame_id = now, OPTICAL
        info.publish(lens)
        image.encoding, image.step = "bgr8", W * 3
        image.data = np.zeros((H, W, 3), dtype=np.uint8).tobytes()
        color.publish(image)

    background(0.1, shoot)

    class _Detector(node_module.VisionHailoNode):
        """Настоящий узел; вместо Hailo - лоадер, который видит человека в центре кадра."""

        NODE_NAME = "pull_detector"

        def _make_loader(self):
            person = {"event_type": "person", "class_name": "person", "class_id": 0, "confidence": 0.9}
            person.update(source_camera=OPTICAL, bbox_cx=0.5, bbox_cy=0.5, bbox_w=0.3, bbox_h=0.6, distance_m=-1.0)
            person.update(embedding_id="", display_name="", attributes_json="")
            return types.SimpleNamespace(infer=lambda frame_id, image: [] if image is None else [dict(person)])

    detector = make_node("pull_detector", lambda _name: _Detector())
    detector._is_real_mode = True
    listener = make_node("pull_listener")
    seen = []
    listener.create_subscription(messages.Observation, "/perception/observations", seen.append, 10)
    executor = SingleThreadedExecutor()
    executor.add_node(detector)
    executor.add_node(listener)
    _until(lambda: executor.spin_once(timeout_sec=0.1) or [one for one in seen if one.base_link_status == "ok"])

    observation = seen[-1]
    stamp = observation.header.stamp.sec + observation.header.stamp.nanosec * 1e-9
    assert any(stamp == pytest.approx(shot, abs=1e-6) for shot in stamps), "штамп наблюдения - не штамп кадра"
    assert observation.position_status == "ok"
    assert observation.position.z == pytest.approx(2.0)
    assert observation.position_base_link.x == pytest.approx(1.884)
    assert observation.map_status == "no_transform"
