"""AprilTag на потолочной камере: кормушка, конфиг, compose, калибровка.

Что проверяется (поведение, не тексты):

* кормушка ``ceiling_tag_feed.py`` переводит YUYV (то, что реально шлёт usb_cam —
  замер 04.11.2026: ``encoding: yuv422_yuy2``, 640×480) в mono8 и прореживает
  15 к/с до 5 Гц;
* пути, которые launch-файл и скрипт ждут в контейнере, через тома compose
  указывают на настоящие файлы репо;
* детектор потолка не пишет в ``/detections`` и общий ``/tf`` OAK-D;
* флаг включения по умолчанию включён, и памяти контейнеру хватает на детектор (#6760);
* camera_info совпадает по размеру с режимом usb_cam, frame_id кадров — оптический
  кадр из URDF;
* ``ceiling_calib.py`` пишет YAML, который читается как camera_info, и (при
  наличии OpenCV) восстанавливает фокус синтетической камеры.

Docker и ROS не нужны.
"""

from __future__ import annotations

import ast
import importlib.util
import re
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
VISION = REPO_ROOT / "docker" / "vision"
COMPOSE = VISION / "docker-compose.yaml"
SCRIPTS = VISION / "scripts" / "ceiling-camera"
LAUNCH = VISION / "config" / "ceiling-camera" / "launch" / "ceiling_apriltag.launch.py"
APRILTAG_CEILING = VISION / "config" / "apriltag" / "ceiling_apriltag.yaml"
APRILTAG_OAK = VISION / "config" / "apriltag" / "apriltag_config.yaml"
CAMERA_PARAMS = VISION / "config" / "ceiling-camera" / "camera_params.yaml"
CAMERA_INFO = VISION / "config" / "ceiling-camera" / "ceiling_camera.yaml"
URDF_GOLDEN = REPO_ROOT / "src" / "rob_box_description" / "test" / "golden" / "rob_box_real.urdf"


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


feed = _load_module("ceiling_tag_feed", SCRIPTS / "ceiling_tag_feed.py")
calib = _load_module("ceiling_calib", SCRIPTS / "ceiling_calib.py")


# ------------------------------------------------------------- кормушка


def _luma(w: int, h: int) -> np.ndarray:
    return (np.arange(w * h, dtype=np.uint32) * 7 % 251).astype(np.uint8).reshape(h, w)


def _yuyv(y: np.ndarray, pad: int = 0) -> bytes:
    h, w = y.shape
    out = np.zeros((h, 2 * w + pad), np.uint8)
    out[:, 0 : 2 * w : 2] = y
    out[:, 1 : 2 * w : 4] = 90  # U
    out[:, 3 : 2 * w : 4] = 200  # V
    return out.tobytes()


def test_yuyv_from_usb_cam_becomes_its_luma():
    y = _luma(640, 480)
    mono = feed.to_mono8("yuv422_yuy2", _yuyv(y), 640, 480, 1280)
    assert mono.shape == (480, 640) and mono.dtype == np.uint8
    assert np.array_equal(mono, y)


def test_yuyv_with_padded_rows():
    y = _luma(6, 4)
    assert np.array_equal(feed.to_mono8("yuv422_yuy2", _yuyv(y, pad=4), 6, 4, 16), y)


def test_uyvy_takes_odd_bytes():
    y = _luma(4, 2)
    raw = np.full((2, 8), 128, np.uint8)
    raw[:, 1::2] = y
    assert np.array_equal(feed.to_mono8("yuv422", raw.tobytes(), 4, 2, 8), y)


def test_mono8_passthrough_and_rgb_to_gray():
    y = _luma(5, 3)
    assert np.array_equal(feed.to_mono8("mono8", y.tobytes(), 5, 3, 5), y)
    rgb = np.zeros((1, 3, 3), np.uint8)
    rgb[0, 0] = (255, 0, 0)
    rgb[0, 1] = (0, 255, 0)
    rgb[0, 2] = (255, 255, 255)
    gray = feed.to_mono8("rgb8", rgb.tobytes(), 3, 1, 9)[0].tolist()
    assert gray[0] == pytest.approx(76, abs=1) and gray[1] == pytest.approx(150, abs=1)
    assert gray[2] == 255
    bgr = rgb[..., ::-1].copy()
    assert feed.to_mono8("bgr8", bgr.tobytes(), 3, 1, 9)[0].tolist() == gray


def test_unknown_encoding_and_short_frame_are_refused():
    with pytest.raises(feed.UnsupportedEncoding):
        feed.to_mono8("16UC1", bytes(8), 2, 2, 4)
    with pytest.raises(ValueError):
        feed.to_mono8("yuv422_yuy2", bytes(10), 4, 2, 8)


def test_rate_gate_thins_15fps_to_5hz():
    gate = feed.RateGate(5.0)
    stamps = [i / 15.0 for i in range(150)]  # 10 с при 15 к/с
    admitted = [t for t in stamps if gate.admit(t)]
    assert len(admitted) == 50
    assert all(b - a == pytest.approx(0.2, abs=1e-6) for a, b in zip(admitted, admitted[1:]))


def test_rate_gate_restarts_when_time_goes_back():
    gate = feed.RateGate(5.0)
    assert gate.admit(100.0)
    assert not gate.admit(100.1)
    assert gate.admit(3.0)  # камеру перезапустили / сим сбросил часы


# ------------------------------------------------------------- compose


def _service() -> dict:
    return yaml.safe_load(COMPOSE.read_text(encoding="utf-8"))["services"]["ceiling-camera"]


def _env(service: dict) -> dict:
    env = service["environment"]
    if isinstance(env, dict):
        return env
    return dict(item.split("=", 1) for item in env)


def _container_to_host(container_path: str) -> Path:
    """Путь в контейнере ceiling-camera → файл репо по томам compose."""
    best = None
    for vol in _service()["volumes"]:
        src, dst = vol.split(":")[:2]
        if container_path == dst or container_path.startswith(dst.rstrip("/") + "/"):
            if best is None or len(dst) > len(best[1]):
                best = (src, dst)
    assert best, f"{container_path} не смонтирован в ceiling-camera"
    src, dst = best
    rel = container_path[len(dst) :].lstrip("/")
    return (VISION / src / rel).resolve()


def test_apriltag_flag_is_on_by_default_and_the_container_has_room_for_it():
    """С #6760 детектор меток потолка включён по умолчанию (консоль и шлем ждут /ceiling_tags/seen).

    Робот 21.12.2026: камера одна — 180–200 MiB, с детектором — до 470 MiB по docker stats; прежние 512m
    оставляли 40 MiB до OOM-kill, а под ним погибла бы и сама камера (usb_cam — PID службы).
    """
    service = _service()
    raw = _env(service)["CEILING_APRILTAG_ENABLED"]
    m = re.fullmatch(r"\$\{CEILING_APRILTAG_ENABLED:-(\w+)\}", raw)
    assert m, raw
    assert m.group(1) == "true"
    limit = str(service["mem_limit"])
    assert re.fullmatch(r"\d+m", limit), limit
    assert int(limit[:-1]) >= 768
    assert str(service["memswap_limit"]) == limit


def test_start_script_launches_detector_only_under_flag():
    text = (SCRIPTS / "start_ceiling_camera.sh").read_text(encoding="utf-8")
    gate = re.search(r'if \[ "\$\{CEILING_APRILTAG_ENABLED:-false\}" = "true" \]; then(.*?)\nfi', text, re.S)
    assert gate, "запуск детектора не под флагом"
    assert "ceiling_apriltag.launch.py" in gate.group(1)
    assert text.count("ceiling_apriltag.launch.py") == gate.group(0).count("ceiling_apriltag.launch.py")
    launch_path = re.search(r"ros2 launch (\S+)", gate.group(1)).group(1)
    assert _container_to_host(launch_path) == LAUNCH.resolve()


# -------------------------------------------------------------- launch


def _launch_nodes() -> list[dict]:
    """Аргументы Node(...) из launch-файла — без импорта launch_ros."""
    tree = ast.parse(LAUNCH.read_text(encoding="utf-8"))
    ns = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and isinstance(node.value, ast.Constant):
            ns[node.targets[0].id] = node.value.value

    def ev(n):
        if isinstance(n, ast.JoinedStr):
            return "".join(ns[v.value.id] if isinstance(v, ast.FormattedValue) else v.value for v in n.values)
        if isinstance(n, ast.Name):
            return ns[n.id]
        if isinstance(n, (ast.List, ast.Tuple)):
            return [ev(e) for e in n.elts]
        if isinstance(n, ast.Dict):
            return {ev(k): ev(v) for k, v in zip(n.keys, n.values)}
        return ast.literal_eval(n)

    return [
        {kw.arg: ev(kw.value) for kw in call.keywords}
        for call in ast.walk(tree)
        if isinstance(call, ast.Call) and getattr(call.func, "id", None) == "Node"
    ]


def _apriltag_node() -> dict:
    (node,) = [n for n in _launch_nodes() if n.get("package") == "apriltag_ros"]
    return node


def test_ceiling_detector_does_not_touch_oak_d_topics():
    remap = dict(_apriltag_node()["remappings"])
    assert remap["detections"] != "/detections"
    assert remap["detections"].startswith("/ceiling_camera/")
    # Кадры тегов tag36h11:<id> совпадают с OAK-D — в общий /tf нельзя.
    assert remap["/tf"].startswith("/ceiling_camera/")


def test_detector_reads_what_the_feed_publishes():
    remap = dict(_apriltag_node()["remappings"])
    image = remap["image_rect"]
    # image_transport::CameraSubscriber ищет camera_info рядом с картинкой.
    assert remap["camera_info"] == image.rsplit("/", 1)[0] + "/camera_info"
    (feed_node,) = [n for n in _launch_nodes() if n.get("name") == "ceiling_tag_feed"]
    out_ns = "/ceiling_camera/apriltag"  # дефолт параметра output_ns в кормушке
    src = (SCRIPTS / "ceiling_tag_feed.py").read_text(encoding="utf-8")
    assert f'"output_ns", "{out_ns}"' in src
    assert image == f"{out_ns}/image"
    assert _container_to_host(feed_node["arguments"][0]) == (SCRIPTS / "ceiling_tag_feed.py").resolve()


def test_feed_publishes_reliable_so_a_reliable_detector_matches_on_any_rmw():
    """Аудит после Lyrical (21.12, прогон 50912142237): ``ceiling_tag_feed`` издавал BEST_EFFORT, ``ceiling_apriltag``
    подписан RELIABLE — в DDS такие не стыкуются. Выход кормушки — RELIABLE (годится и подписчикам BEST_EFFORT)."""
    src = (SCRIPTS / "ceiling_tag_feed.py").read_text(encoding="utf-8")
    assert re.search(r"feed_qos = QoSProfile\(depth=1, reliability=ReliabilityPolicy\.RELIABLE\)", src)
    publishers = re.findall(r"create_publisher\((\w+), f\"\{out_ns\}/(\w+)\", (\w+)\)", src)
    assert publishers == [("Image", "image", "feed_qos"), ("CameraInfo", "camera_info", "feed_qos")]


def test_feed_is_throttled_to_5hz_or_less():
    (feed_node,) = [n for n in _launch_nodes() if n.get("name") == "ceiling_tag_feed"]
    rate = feed_node["parameters"][0]["rate_hz"]
    assert 0 < rate <= 5.0


# ------------------------------------------------------- конфиг apriltag


def test_ceiling_apriltag_config_matches_node_and_keeps_load_low():
    node = _apriltag_node()
    (params_path,) = node["parameters"]
    host = _container_to_host(params_path)
    assert host == APRILTAG_CEILING.resolve()
    cfg = yaml.safe_load(host.read_text(encoding="utf-8"))
    params = cfg[node["name"]]["ros__parameters"]
    oak = yaml.safe_load(APRILTAG_OAK.read_text(encoding="utf-8"))["apriltag"]["ros__parameters"]
    assert params["family"] == oak["family"] == "36h11"
    assert params["size"] == pytest.approx(0.119)  # чёрный квадрат, замер Шифу
    assert params["image_transport"] == "raw"  # mono8 из кормушки, без JPEG
    assert params["detector"]["threads"] == 1
    assert params["detector"]["decimate"] >= 2.0


# ------------------------------------------------- camera_info и frame_id


def _usb_cam_params() -> dict:
    return yaml.safe_load(CAMERA_PARAMS.read_text(encoding="utf-8"))["/**"]["ros__parameters"]


def test_camera_info_matches_usb_cam_mode():
    p = _usb_cam_params()
    info = yaml.safe_load(CAMERA_INFO.read_text(encoding="utf-8"))
    assert (info["image_width"], info["image_height"]) == (p["image_width"], p["image_height"])
    k = info["camera_matrix"]["data"]
    pm = info["projection_matrix"]["data"]
    assert 0 < k[2] < info["image_width"] and 0 < k[5] < info["image_height"]
    # apriltag_node берёт fx, fy, cx, cy из P.
    if info["distortion_model"] == feed.FISHEYE_MODEL:
        # Широкая линза (#7492): P - камера выпрямленного кадра, фокус в ней короче, пиксели квадратные.
        assert pm[0] == pm[5] and 0 < pm[0] < k[0]
    else:
        assert (pm[0], pm[5], pm[2], pm[6]) == (k[0], k[4], k[2], k[5])
    assert p["camera_info_url"].startswith("file://")
    assert _container_to_host(p["camera_info_url"][len("file://") :]) == CAMERA_INFO.resolve()


def test_camera_info_is_the_calibration_not_the_estimate():
    """В конфиге калибровка (11.12.2026), а не оценка по одному кадру тега: fx = fy = 1316, D = 0."""
    text = CAMERA_INFO.read_text(encoding="utf-8")
    info = yaml.safe_load(text)
    k = info["camera_matrix"]["data"]
    d = info["distortion_coefficients"]["data"]
    assert "RMS" in text and "ОЦЕНКА" not in text
    assert abs(k[0] / k[4] - 1) < 0.01  # пиксели квадратные
    if info["distortion_model"] == feed.FISHEYE_MODEL:
        assert len(d) == 4 and d[2:] == [0, 0]  # свободны k1 и k2 (ceiling_calib.solve_fisheye)
    else:
        # Узкий угол обзора определяет только k1 (инструкция, §2); остальные коэффициенты — нули.
        assert d[0] < -0.1 and d[1:] == [0, 0, 0, 0]


def test_usb_cam_frame_id_is_the_urdf_optical_frame():
    """usb_cam 0.8 читает ``frame_id`` (camera_frame_id игнорирует → default_cam)."""
    p = _usb_cam_params()
    assert "camera_frame_id" not in p
    assert p["frame_id"] == "ceiling_camera_optical_frame"
    assert f'<link name="{p["frame_id"]}"/>' in URDF_GOLDEN.read_text(encoding="utf-8")


def test_dockerfile_installs_detector():
    # Дистрибутив — из манифеста сборки (defaults.ros_distro), а не зашитый humble: на feature/lyrical
    # образ ставит ros-lyrical-apriltag-ros (#6302), на develop — ros-humble-…
    manifest = yaml.safe_load((REPO_ROOT / "docker" / "build-manifest.yaml").read_text(encoding="utf-8"))
    distro = manifest["defaults"]["ros_distro"]
    text = (VISION / "ceiling-camera" / "Dockerfile").read_text(encoding="utf-8")
    assert f"ros-{distro}-apriltag-ros" in text
    assert "python3-numpy" in text


# ------------------------------------------------------------ калибровка


def test_calibration_yaml_is_a_camera_info():
    k = [[1300.0, 0, 321.5], [0, 1298.0, 239.0], [0, 0, 1]]
    text = calib.camera_info_yaml(640, 480, k, [0.1, -0.2, 0.0, 0.0], rms=0.31, views=22)
    info = yaml.safe_load(text)
    assert (info["image_width"], info["image_height"]) == (640, 480)
    assert info["camera_name"] == "ceiling_camera"
    assert info["camera_matrix"]["data"] == pytest.approx([1300, 0, 321.5, 0, 1298, 239, 0, 0, 1])
    assert info["distortion_coefficients"]["data"] == pytest.approx([0.1, -0.2, 0, 0, 0])
    assert info["projection_matrix"]["data"] == pytest.approx([1300, 0, 321.5, 0, 0, 1298, 239, 0, 0, 0, 1, 0])
    assert info["distortion_model"] == "plumb_bob"


def test_pgm_roundtrip(tmp_path):
    img = _luma(7, 3)
    path = tmp_path / "f.pgm"
    calib.write_pgm(path, img)
    raw = path.read_bytes()
    header = b"P5\n7 3\n255\n"
    assert raw.startswith(header)
    assert np.array_equal(np.frombuffer(raw[len(header) :], np.uint8).reshape(3, 7), img)


def test_calibrate_recovers_synthetic_focal(tmp_path):
    """Синтетическая камера f=1300, 640×480 — калибровка возвращает её K."""
    cv2 = pytest.importorskip("cv2")
    cols, rows, sq = 8, 6, 0.025
    k_true = np.array([[1300.0, 0, 320.0], [0, 1300.0, 240.0], [0, 0, 1]])
    obj = calib.board_points(cols, rows, sq)
    # Растр доски: клетка 40 px, поле 1 клетка.
    px = 40
    board = np.full(((rows + 3) * px, (cols + 3) * px), 255, np.uint8)
    for r in range(rows + 1):
        for c in range(cols + 1):
            if (r + c) % 2 == 0:
                board[(r + 1) * px : (r + 2) * px, (c + 1) * px : (c + 2) * px] = 0
    # Внутренний угол (i, j) доски ↔ пиксель растра ((i+2)·px, (j+2)·px).
    src = np.float32(
        [[2 * px, 2 * px], [(cols + 1) * px, 2 * px], [(cols + 1) * px, (rows + 1) * px], [2 * px, (rows + 1) * px]]
    )
    corners_m = np.float32(
        [[0, 0, 0], [(cols - 1) * sq, 0, 0], [(cols - 1) * sq, (rows - 1) * sq, 0], [0, (rows - 1) * sq, 0]]
    )
    rng = np.random.default_rng(4)
    for n in range(18):
        rvec = np.array([rng.uniform(-0.4, 0.4), rng.uniform(-0.4, 0.4), rng.uniform(-0.3, 0.3)])
        tvec = np.array([rng.uniform(-0.12, 0.0), rng.uniform(-0.09, 0.0), rng.uniform(0.9, 1.2)])
        dst, _ = cv2.projectPoints(corners_m, rvec, tvec, k_true, None)
        h = cv2.getPerspectiveTransform(src, dst.reshape(4, 2).astype(np.float32))
        img = cv2.warpPerspective(board, h, (640, 480), borderValue=255)
        calib.write_pgm(tmp_path / f"v{n:02d}.pgm", img)
    files = sorted(tmp_path.glob("*.pgm"))
    w, hgt, k, d, rms, views = calib.calibrate(files, cols, rows, sq)
    assert (w, hgt) == (640, 480)
    assert views >= calib.MIN_VIEWS
    assert k[0][0] == pytest.approx(1300, rel=0.03)
    assert k[1][1] == pytest.approx(1300, rel=0.03)
    assert rms < 1.0
    assert obj.shape == (cols * rows, 3)


def test_release_object_refuses_board_that_looks_the_same_after_half_turn():
    """8×6 углов (9×7 клеток) совпадает с собой при повороте на 180°: углы между кадрами не сопоставить."""
    with pytest.raises(SystemExit, match="разной чётности"):
        calib.calibrate([], 8, 6, 0.025, release_object=True)


def test_sector_detector_numbers_corners_the_same_way_after_half_turn():
    """Доска 10×7 клеток, повёрнутая на 180°: угол с тем же номером — то же место листа."""
    cv2 = pytest.importorskip("cv2")
    cols, rows, px = 9, 6, 40
    board = np.full(((rows + 3) * px, (cols + 3) * px), 255, np.uint8)
    for r in range(rows + 1):
        for c in range(cols + 1):
            if (r + c) % 2 == 0:
                board[(r + 1) * px : (r + 2) * px, (c + 1) * px : (c + 2) * px] = 0
    board = cv2.GaussianBlur(board, (5, 5), 1.0)
    upright = calib.find_corners(board, cols, rows, sector=True).reshape(-1, 2)
    turned = calib.find_corners(np.ascontiguousarray(board[::-1, ::-1]), cols, rows, sector=True).reshape(-1, 2)
    h, w = board.shape
    # Угол 0 — у тёмной угловой клетки; на растре это левый верхний внутренний угол.
    assert upright[0] == pytest.approx([2 * px - 0.5, 2 * px - 0.5], abs=1.0)
    assert turned == pytest.approx(np.array([w - 1, h - 1]) - upright, abs=0.5)


def test_release_object_recovers_camera_from_board_that_is_not_flat():
    """Лист ушёл из плоскости на 3 мм (как на съёмке 11.12.2026): плоская модель завышает фокус на 2 %
    и уводит центр на 34 px, уточнение формы возвращает камеру."""
    cv2 = pytest.importorskip("cv2")
    cols, rows, sq = 9, 6, 0.019
    k_true = np.array([[1350.0, 0, 330.0], [0, 1350.0, 212.0], [0, 0, 1]])
    d_true = np.array([-0.41, 0.0, 0.0, 0.0, 0.0])
    nominal = calib.board_points(cols, rows, sq)
    warped = nominal.astype(np.float64)
    u, v = warped[:, 0] / ((cols - 1) * sq), warped[:, 1] / ((rows - 1) * sq)
    warped[:, 2] = 0.003 * (u * v - 2.0 * u * (1 - u) * (v - 0.5))  # скрутка и прогиб, до 3 мм
    rng = np.random.default_rng(7)
    views = []
    while len(views) < 24:
        rvec = np.array([rng.uniform(-0.8, 0.8), rng.uniform(-0.8, 0.8), rng.uniform(-0.6, 0.6)])
        tvec = np.array([rng.uniform(-0.13, -0.02), rng.uniform(-0.09, 0.0), rng.uniform(0.45, 0.75)])
        pts, _ = cv2.projectPoints(warped, rvec, tvec, k_true, d_true)
        pts = pts.reshape(-1, 2)
        if pts.min() > 5 and pts[:, 0].max() < 635 and pts[:, 1].max() < 475:
            views.append((pts + rng.normal(0, 0.03, pts.shape)).astype(np.float32).reshape(-1, 1, 2))
    rms_flat, k_flat, _, _ = calib.solve(nominal, views, (640, 480), cols, False, "k1")
    rms, k, d, per_view = calib.solve(nominal, views, (640, 480), cols, True, "k1")
    assert rms_flat > 0.3 and abs(k_flat[0][0] - 1350) > 13 and abs(k_flat[0][2] - 330) > 15
    assert rms < 0.1 and per_view.max() < 0.1
    assert k[0][0] == pytest.approx(1350, rel=0.003) and k[1][1] == pytest.approx(1350, rel=0.003)
    assert k[0][2] == pytest.approx(330, abs=3) and k[1][2] == pytest.approx(212, abs=3)
    assert d[0] == pytest.approx(-0.41, abs=0.02) and list(d[1:]) == [0, 0, 0, 0]


# ------------------------------------------------------------- выпрямление кадра (#5896)

#: Калибровка обычной линзы, 11.12.2026: выпрямление plumb_bob проверяется на ней и после замены линзы (#7492).
K_REAL = [1350.924866, 0.0, 331.561503, 0.0, 1349.091818, 211.273143, 0.0, 0.0, 1.0]
D_REAL = [-0.410290, 0.0, 0.0, 0.0, 0.0]
CENTER = (K_REAL[2], K_REAL[5])


def test_frame_without_distortion_passes_as_it_is():
    """Сим (#5877): дисторсии нет — тот же кадр, OpenCV не нужен."""
    frame = _luma(64, 48)
    assert not feed.has_distortion([0.0] * 5) and not feed.has_distortion([])
    assert feed.Rectifier().apply(frame, K_REAL, [0.0] * 5) is frame


def test_camera_of_the_robot_is_straightened_into_its_projection_matrix():
    """Что лежит в ``projection_matrix`` калибровки, то детектор и получит - с любой линзой."""
    info = yaml.safe_load(CAMERA_INFO.read_text(encoding="utf-8"))
    assert feed.has_distortion(info["distortion_coefficients"]["data"])
    pm = info["projection_matrix"]["data"]
    straight = feed.rectified_projection(info["camera_matrix"]["data"], info["distortion_model"], pm)
    assert straight == pytest.approx(pm)


def test_ordinary_lens_has_distortion_and_straight_projection_is_k():
    assert feed.has_distortion(D_REAL)
    k = [float(v) for v in K_REAL]
    assert feed.rectified_projection(K_REAL)[:3] == k[:3] and feed.rectified_projection(K_REAL)[3::4] == [0.0] * 3


def _dot_seen_by_the_real_camera(ideal_uv, size=(640, 480)):
    """Кадр настоящей камеры (K, D калибровки) с яркой точкой там, где идеальная камера без дисторсии видит
    ``ideal_uv``; вторым — где точка легла в настоящем кадре."""
    cv2 = pytest.importorskip("cv2")
    matrix = np.array(K_REAL, float).reshape(3, 3)
    ray = [[(ideal_uv[0] - matrix[0, 2]) / matrix[0, 0], (ideal_uv[1] - matrix[1, 2]) / matrix[1, 1], 1.0]]
    pts, _ = cv2.projectPoints(np.array(ray), np.zeros(3), np.zeros(3), matrix, np.array(D_REAL, float))
    u, v = (float(c) for c in pts[0, 0])
    frame = np.zeros((size[1], size[0]), np.uint8)
    cv2.circle(frame, (int(round(u * 16)), int(round(v * 16))), 3 * 16, 255, -1, lineType=cv2.LINE_AA, shift=4)
    return frame, (u, v)


def _centroid(frame):
    ys, xs = np.nonzero(frame > 0)
    weights = frame[ys, xs].astype(float)
    return float((xs * weights).sum() / weights.sum()), float((ys * weights).sum() / weights.sum())


@pytest.mark.parametrize("ideal", [CENTER, (60.0, 40.0), (590.0, 440.0), (45.0, 430.0), (600.0, 30.0)])
def test_straight_frame_puts_a_point_where_the_pinhole_camera_sees_it(ideal):
    """После выпрямления точка там, где её видит камера без дисторсии с той же K, — по таким лучам apriltag_node
    и считает позу метки. У этих точек настоящий кадр сдвигает их на 7–9 px, в самых углах — на 13–20 px."""
    frame, seen_at = _dot_seen_by_the_real_camera(ideal)
    straight = feed.Rectifier().apply(frame, K_REAL, D_REAL)
    assert straight.shape == frame.shape and straight.dtype == np.uint8
    assert _centroid(straight) == pytest.approx(ideal, abs=0.5)
    if ideal != CENTER:
        assert np.hypot(seen_at[0] - ideal[0], seen_at[1] - ideal[1]) > 5, "у края было что выпрямлять (7–9 px)"


def test_maps_are_built_once_per_calibration():
    pytest.importorskip("cv2")
    rect = feed.Rectifier()
    frame = _luma(640, 480)
    rect.apply(frame, K_REAL, D_REAL)
    first = rect._maps
    rect.apply(frame, K_REAL, D_REAL)
    assert rect._maps is first, "та же калибровка — те же карты"
    rect.apply(frame, K_REAL, [-0.2, 0.0, 0.0, 0.0, 0.0])
    assert rect._maps is not first, "новая калибровка — новые карты"


# ------------------------------------------------------------- широкая линза (#7492)

#: Линза 1,8 мм от FPV-камеры на нашей камере, прикидка: 400 px фокуса, 92° по длинной стороне кадра.
K_WIDE = np.array([[400.0, 0, 326.0], [0, 400.0, 235.0], [0, 0, 1.0]])
D_WIDE = np.array([-0.035, 0.012, 0.0, 0.0])


def _wide_views(warp_m: float, count: int = 24, cols: int = 9, rows: int = 6, square: float = 0.025):
    """Углы доски, как их увидит широкая линза: доска в 14–38 см, по всему кадру и с наклоном."""
    cv2 = pytest.importorskip("cv2")
    board = calib.board_points(cols, rows, square).astype(np.float64)
    u, v = board[:, 0] / ((cols - 1) * square), board[:, 1] / ((rows - 1) * square)
    shaped = board.copy()
    shaped[:, 2] = warp_m * (u * v - 2.0 * u * (1 - u) * (v - 0.5))
    rng = np.random.default_rng(5)
    views = []
    while len(views) < count:
        yaw, pitch = np.radians(rng.uniform(-42, 42)), np.radians(rng.uniform(-32, 32))
        aim = np.array([np.tan(yaw), np.tan(pitch), 1.0])
        rvec = np.array([rng.uniform(-0.8, 0.8), rng.uniform(-0.8, 0.8), rng.uniform(-0.6, 0.6)])
        rotation, _ = cv2.Rodrigues(rvec)
        tvec = aim / np.linalg.norm(aim) * rng.uniform(0.14, 0.38) - rotation @ board.mean(axis=0)
        if ((rotation @ shaped.T).T + tvec)[:, 2].min() < 0.03:
            continue
        seen, _ = cv2.fisheye.projectPoints(shaped.reshape(1, -1, 3), rvec, tvec, K_WIDE, D_WIDE)
        seen = seen.reshape(-1, 2)
        if seen.min() > 5 and seen[:, 0].max() < 634 and seen[:, 1].max() < 474:
            views.append((seen + rng.normal(0, 0.05, seen.shape)).astype(np.float32).reshape(-1, 1, 2))
    return board, views


def _ray_error_deg(k, d) -> np.ndarray:
    """На сколько градусов расходятся лучи найденной и настоящей линзы по всему кадру."""
    import cv2

    grid = np.array([[[x, y] for x in range(10, 640, 45) for y in range(10, 480, 45)]], dtype=np.float64)

    def rays(matrix, coefficients):
        flat = cv2.fisheye.undistortPoints(grid, matrix, np.asarray(coefficients, float).reshape(-1, 1)).reshape(-1, 2)
        full = np.column_stack([flat, np.ones(len(flat))])
        return full / np.linalg.norm(full, axis=1)[:, None]

    return np.degrees(np.arccos(np.clip((rays(K_WIDE, D_WIDE) * rays(k, d)).sum(axis=1), -1.0, 1.0)))


@pytest.mark.parametrize(("warp_m", "middle", "edge"), [(0.0, 0.05, 0.15), (0.002, 0.45, 0.6)])
def test_fisheye_calibration_recovers_the_wide_lens(warp_m, middle, edge):
    """Плоский лист - линза возвращается точно; лист с изгибом 2 мм - лучи врут на доли градуса, но не у края вдвое."""
    board, views = _wide_views(warp_m)
    rms, k, d, per_view = calib.solve_fisheye(board, views, (640, 480))
    error = _ray_error_deg(k, d)
    assert float(np.median(error)) < middle and float(error.max()) < edge
    assert k[0][0] == pytest.approx(400, rel=0.005) and rms < 0.4 and len(per_view) == len(views)
    assert list(d[2:]) == [0.0, 0.0], "k3 и k4 подгоняли бы изгиб листа"


def test_fisheye_yaml_carries_the_straight_camera_in_p():
    """P - камера уже выпрямленного кадра: угол обзора сохранён, пиксели квадратные, центр в середине."""
    pytest.importorskip("cv2")
    straight = calib.straight_matrix(K_WIDE, D_WIDE, (640, 480))
    info = yaml.safe_load(
        calib.camera_info_yaml(640, 480, K_WIDE, D_WIDE, model=calib.FISHEYE_MODEL, straight=straight)
    )
    assert info["distortion_model"] == "equidistant"
    assert info["distortion_coefficients"]["cols"] == 4 == len(info["distortion_coefficients"]["data"])
    assert info["camera_matrix"]["data"] == pytest.approx(K_WIDE.ravel())
    p = info["projection_matrix"]["data"]
    assert p[0] == p[5] and (p[2], p[6]) == (319.5, 239.5)
    half_angle = np.degrees(np.arctan(320 / p[0]))
    assert 45 < half_angle <= calib.STRAIGHT_MAX_ANGLE_DEG, "середины боковых сторон остались в кадре"
    assert np.degrees(np.arctan(320 / K_WIDE[0][0])) < 40, "с прежним фокусом кадр потерял бы края"


def test_very_wide_lens_is_cut_at_the_angle_limit():
    pytest.importorskip("cv2")
    narrow_focal = K_WIDE.copy()
    narrow_focal[0, 0] = narrow_focal[1, 1] = 230.0  # 160° по длинной стороне
    straight = calib.straight_matrix(narrow_focal, np.zeros(4), (640, 480))
    assert np.degrees(np.arctan(320 / straight[0][0])) == pytest.approx(calib.STRAIGHT_MAX_ANGLE_DEG, abs=0.01)


def test_fisheye_and_board_refinement_do_not_mix():
    with pytest.raises(SystemExit, match="уберите --release-object"):
        calib.calibrate([], 9, 6, 0.025, release_object=True, lens="fisheye")


@pytest.mark.parametrize("ray_deg", [(0.0, 0.0), (40.0, 0.0), (-38.0, 20.0), (15.0, -30.0)])
def test_wide_frame_is_straightened_into_the_camera_of_p(ray_deg):
    """Точка в стороне ``ray_deg`` от оси после выпрямления лежит там, где её видит камера P: по ней детектор и
    считает позу метки. На 40° сырой кадр сдвигает точку на десятки пикселей."""
    cv2 = pytest.importorskip("cv2")
    ray = np.array([[[np.tan(np.radians(ray_deg[0])), np.tan(np.radians(ray_deg[1])), 1.0]]])
    seen, _ = cv2.fisheye.projectPoints(ray, np.zeros(3), np.zeros(3), K_WIDE, D_WIDE)
    u, v = (float(c) for c in seen[0, 0])
    frame = np.zeros((480, 640), np.uint8)
    cv2.circle(frame, (int(round(u * 16)), int(round(v * 16))), 3 * 16, 255, -1, lineType=cv2.LINE_AA, shift=4)
    straight = calib.straight_matrix(K_WIDE, D_WIDE, (640, 480))
    p = np.hstack([straight, np.zeros((3, 1))]).ravel()
    result = feed.Rectifier().apply(frame, K_WIDE.ravel(), list(D_WIDE), feed.FISHEYE_MODEL, p)
    expected = (straight[0][0] * ray[0, 0, 0] + straight[0][2], straight[1][1] * ray[0, 0, 1] + straight[1][2])
    assert _centroid(result) == pytest.approx(expected, abs=0.6)


def test_feed_projection_follows_the_lens_model():
    p = [292.0, 0.0, 319.5, 0.0, 0.0, 292.0, 239.5, 0.0, 0.0, 0.0, 1.0, 0.0]
    k = list(K_WIDE.ravel())
    assert feed.rectified_projection(k, "equidistant", p) == p
    straight_k = [400.0, 0.0, 326.0, 0.0, 0.0, 400.0, 235.0, 0.0, 0.0, 0.0, 1.0, 0.0]
    assert feed.rectified_projection(k, "equidistant", [0.0] * 12) == straight_k, "P не заполнена - берётся K"
    assert feed.rectified_projection(k, "plumb_bob", p) == straight_k, "у обычной линзы P всегда [K | 0]"


def test_straight_frame_is_announced_as_plumb_bob_with_zeros():
    """Нулевая дисторсия у ``equidistant`` - всё ещё рыбий глаз: выпрямленный кадр обязан назваться plumb_bob."""
    source = (SCRIPTS / "ceiling_tag_feed.py").read_text(encoding="utf-8")
    straight = next(
        node
        for node in ast.walk(ast.parse(source))
        if isinstance(node, ast.FunctionDef) and node.name == "_straight"
    )
    assigned = {
        ast.unparse(statement.targets[0]): ast.unparse(statement.value)
        for statement in ast.walk(straight)
        if isinstance(statement, ast.Assign)
    }
    assert assigned["out.distortion_model"] == "'plumb_bob'" and assigned["out.d"] == "[0.0] * 5"
