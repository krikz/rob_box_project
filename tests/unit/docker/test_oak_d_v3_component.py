"""OAK-D на Lyrical (#6302): драйвер depthai-ros 3.x — компонентом, udev хоста — в контейнер, USB 2.0.

Первое испытание Lyrical (Vision Pi, 20.12.2026) дало три отказа подряд, тест держит каждую правку:

1. **Поиск после загрузки.** depthai 3.13 из apt ищет камеру системным libusb с udev; после заливки прошивки
   MyriadX перенумеровывается (``03e7:2485`` → ``03e7:f63b``), и без базы udev хоста новый узел в контейнере не
   виден: «Failed to find device after booting, X_LINK_DEVICE_NOT_FOUND». С томом ``/run/udev:/run/udev:ro`` —
   «Driver … connected!» (11:11Z).
2. **Способ запуска.** Исполняемый ``driver`` сам слинкован с ``libdepthai_ros_driver.so``, классы конвейера
   регистрируются до pluginlib: «MultiLibraryClassLoader: Could not create object of class type
   depthai_ros_driver::pipeline_gen::RGBD as no factory exists for it». Пакет 3.5.0 сам запускает драйвер
   компонентом ``depthai_ros_driver::Driver`` в ``rclcpp_components/component_container``
   (``share/depthai_ros_driver/launch/driver.launch.py``) — так и у нас.
3. **Скорость USB.** С ``SUPER`` камера после заливки прошивки сразу сбрасывается в загрузчик, с ``HIGH`` — встаёт.
4. **Моно-камеры OAK-D-LITE** (OV7251) — только 640×480. v3 просит их размером обработки стерео
   (``depth.i_width/i_height``); с 1280×720: «Camera(2) - No available sensor config». С 640×480 — «Driver ready!»,
   цвет и глубина по 5 Гц, глубина выровнена к RGB и выходит 1280×720 (camera_info глубины, 12:03Z).
"""

import ast
import re
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[3]
VISION = ROOT / "docker" / "vision"
LAUNCH = VISION / "config" / "oak-d" / "launch" / "oakd_with_apriltag.launch.py"
COMPOSE = VISION / "docker-compose.yaml"
CONFIG = VISION / "config" / "oak-d" / "oak_d_config.yaml"
DOCKERFILE = VISION / "oak-d" / "Dockerfile"

# Командная строка контейнера компонентов, как её строит launch_ros для ComposableNodeContainer
CONTAINER_CMDLINE = (
    "/opt/ros/lyrical/lib/rclcpp_components/component_container --ros-args -r __node:=camera_container "
    "-r __ns:=/camera"
)


def _calls(tree: ast.AST, name: str) -> list[ast.Call]:
    return [
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.Call)
        and (getattr(node.func, "id", None) == name or getattr(node.func, "attr", None) == name)
    ]


def _keywords(call: ast.Call) -> dict:
    values = {}
    for keyword in call.keywords:
        try:
            values[keyword.arg] = ast.literal_eval(keyword.value)
        except ValueError:
            values[keyword.arg] = keyword.value
    return values


def _oak_d_service() -> dict:
    return yaml.safe_load(COMPOSE.read_text(encoding="utf-8"))["services"]["oak-d"]


def test_driver_is_a_component_in_a_component_container():
    tree = ast.parse(LAUNCH.read_text(encoding="utf-8"))

    containers = [_keywords(call) for call in _calls(tree, "ComposableNodeContainer")]
    assert len(containers) == 1, "драйвер — в одном контейнере компонентов"
    container = containers[0]
    assert container["package"] == "rclcpp_components"
    assert container["executable"] == "component_container"
    assert (container["namespace"], container["name"]) == ("camera", "camera_container")

    nodes = [_keywords(call) for call in _calls(tree, "ComposableNode")]
    drivers = [node for node in nodes if node.get("package") == "depthai_ros_driver"]
    assert len(drivers) == 1
    driver = drivers[0]
    assert driver["package"] == "depthai_ros_driver"
    assert driver["plugin"] == "depthai_ros_driver::Driver"
    # путь узла /camera/camera — ключ /camera/camera: в oak_d_config.yaml
    assert (driver["namespace"], driver["name"]) == ("camera", "camera")
    assert driver["parameters"] == ["/config/oak-d/oak_d_config.yaml"]
    assert "/camera/camera:" in CONFIG.read_text(encoding="utf-8")


def test_driver_executable_is_not_started_directly():
    tree = ast.parse(LAUNCH.read_text(encoding="utf-8"))
    executables = [_keywords(call).get("executable") for call in _calls(tree, "Node")]
    assert "driver" not in executables, "исполняемый `driver`: pluginlib не находит pipeline_gen::RGBD"
    assert executables == [], "отдельных процессов нет: драйвер и детектор меток — компоненты одного контейнера"


def _module_constant(tree: ast.Module, name: str):
    (value,) = [
        node.value
        for node in tree.body
        if isinstance(node, ast.Assign) and any(getattr(target, "id", None) == name for target in node.targets)
    ]
    return ast.literal_eval(value)


def test_apriltag_detector_is_a_component_next_to_the_driver_on_the_raw_frame():
    """Метки — компонентом в контейнере драйвера, кадр внутри процесса без JPEG (оценка Lyrical 20.12.2026).

    Отдельным процессом с ``image_transport: compressed`` детектор заставлял драйвер всё время кодировать JPEG
    1280×720 5 Гц и искал углы меток по JPEG-артефактам.
    """
    tree = ast.parse(LAUNCH.read_text(encoding="utf-8"))
    nodes = {kw["plugin"]: kw for kw in (_keywords(call) for call in _calls(tree, "ComposableNode"))}
    assert set(nodes) == {"depthai_ros_driver::Driver", "AprilTagNode"}
    tag = nodes["AprilTagNode"]
    assert tag["package"] == "apriltag_ros"
    # без namespace: компонент не наследует /camera контейнера, узел — /apriltag, ключ apriltag: в конфиге
    assert tag["name"] == "apriltag" and "namespace" not in tag
    assert tag["parameters"] == ["/config/apriltag/apriltag_config.yaml"]
    assert dict(tag["remappings"]) == {
        "image_rect": "/camera/camera/color/image_raw",
        "camera_info": "/camera/camera/color/camera_info",
        "detections": "/detections",
    }
    # кадр внутри процесса: у обоих узлов use_intra_process_comms
    intra = _module_constant(tree, "INTRA_PROCESS")
    assert intra == [{"use_intra_process_comms": True}]
    for node in nodes.values():
        assert getattr(node["extra_arguments"], "id", None) == "INTRA_PROCESS"
    config = yaml.safe_load((VISION / "config" / "apriltag" / "apriltag_config.yaml").read_text(encoding="utf-8"))
    params = config["apriltag"]["ros__parameters"]
    assert params["image_transport"] == "raw"
    assert params["family"] == "36h11" and params["size"] == 0.119


def test_healthcheck_finds_the_component_container_but_not_itself():
    test = _oak_d_service()["healthcheck"]["test"]
    command = test[1]
    pattern = re.search(r"pgrep -f '([^']+)'", command).group(1)

    assert re.search(pattern, CONTAINER_CMDLINE), "healthcheck не узнаёт контейнер компонентов драйвера"
    # Скобки в начале шаблона: pgrep не находит собственный `sh -c`, в строке которого шаблон есть буквально
    assert not re.search(pattern, f"/bin/sh -c {command}")
    assert not re.search(pattern, "/opt/ros/lyrical/lib/depthai_ros_driver/driver --ros-args -r __node:=camera")
    assert "oak_frame_watchdog.py check" in command


def test_oak_d_sees_the_host_udev_read_only():
    volumes = _oak_d_service()["volumes"]
    assert "/run/udev:/run/udev:ro" in volumes
    assert "/dev/bus/usb:/dev/bus/usb" in volumes


def test_usb_speed_is_high():
    config = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
    assert config["/camera/camera"]["ros__parameters"]["driver"]["i_usb_speed"] == "HIGH"


def test_image_build_checks_the_container_and_the_component():
    text = DOCKERFILE.read_text(encoding="utf-8")
    assert "ros2 pkg executables rclcpp_components | grep -qx 'rclcpp_components component_container'" in text
    assert "ros2 component types | grep -qx '  depthai_ros_driver::Driver'" in text
    assert "ros2 pkg executables depthai_ros_driver | grep -qx 'depthai_ros_driver driver'" not in text


def test_stereo_processing_size_fits_the_oak_d_lite_mono_sensors():
    params = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))["/camera/camera"]["ros__parameters"]
    depth = params["depth"]
    assert (depth["i_width"], depth["i_height"]) == (640, 480), "OV7251 у OAK-D-LITE — только 640×480"
    # глубина выровнена к цвету: выходит его размером, это и ждёт gaze.py (STATUS_DEPTH_SIZE_MISMATCH иначе)
    assert depth["i_aligned"] is True
    assert depth["i_board_socket_id"] == 0
    assert (params["color"]["i_width"], params["color"]["i_height"]) == (1280, 720)
