#!/usr/bin/env python3
"""Калибровка потолочной камеры по шахматке без графики.

Инструкция: docs/guides/ceiling-camera-calibration.md.

Два шага:

``capture``   — в контейнере ceiling-camera (rclpy есть, графики нет):
    сохраняет кадры ``/ceiling_camera/image_raw`` в PGM (mono8) раз в
    ``--every`` секунд. Нужен только numpy.

        docker exec -it ceiling-camera bash -c 'source /opt/ros/$ROS_DISTRO/setup.bash && \\
            python3 /scripts/ceiling_calib.py capture --out /tmp/ceiling_calib --count 40'

``calibrate`` — где угодно с OpenCV (``pip install opencv-python numpy pyyaml``):
    ищет углы шахматки, считает K и дисторсию, пишет YAML в формате
    camera_info_manager (тот же, что ost.yaml у camera_calibration).

        python ceiling_calib.py calibrate --images ./ceiling_calib --cols 9 --rows 6 \\
            --square 0.025 --release-object --distortion k1 --out ceiling_camera.yaml

``--cols``/``--rows`` — число ВНУТРЕННИХ углов (доска 10×7 клеток → 9×6).

``--release-object`` — доска жёсткая, но не идеально плоская (лист на плите): её форма
уточняется вместе с камерой. Без него лист, ушедший из плоскости на 1–2 мм, даёт RMS
больше 1 px (съёмка 11.12.2026: 1,03 px против 0,21 px).

``--lens fisheye`` — широкая линза (1,8 мм от FPV-камеры, #7492). Модель plumb_bob на краю
такого кадра расходится, поэтому здесь другая: ``cv2.fisheye`` (в ROS — ``equidistant``), четыре
коэффициента. В ``projection_matrix`` тогда лежит камера уже выпрямленного кадра: её фокус
короче, чтобы кадр после выпрямления сохранил угол обзора (:func:`straight_matrix`).
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path
from typing import Iterable, Optional, Sequence

import numpy as np

CAMERA_NAME = "ceiling_camera"
#: Минимум кадров с найденной доской. camera_calibration требует сопоставимое
#: число; меньше — K и дисторсия плохо обусловлены.
MIN_VIEWS = 15
#: Какие коэффициенты plumb_bob свободны, остальные равны нулю (имена флагов OpenCV).
#: У камеры с узким углом обзора (≈27°×20°) k2, k3 и тангенциальные не определяются:
#: на съёмке 11.12.2026 ошибку на отложенных кадрах они не уменьшали, а центр кадра
#: с ними гулял на десятки пикселей.
DISTORTION_MODELS = {
    "full": (),
    "k1k2": ("CALIB_FIX_K3", "CALIB_ZERO_TANGENT_DIST"),
    "k1": ("CALIB_FIX_K3", "CALIB_FIX_K2", "CALIB_ZERO_TANGENT_DIST"),
}
#: Кадр выбрасывается, если его ошибка больше стольких медиан по кадрам и больше
#: OUTLIER_VIEW_FLOOR: так уходит кадр с промахом детектора (смаз, дефект печати).
OUTLIER_VIEW_FACTOR = 3.0
OUTLIER_VIEW_FLOOR = 0.5
#: Широкая линза: имя модели дисторсии в ``camera_info`` (REP 104 / image_geometry) и сколько в ней чисел.
FISHEYE_MODEL = "equidistant"
FISHEYE_COEFFICIENTS = 4
#: Дальше этого угла от оси выпрямленный кадр не тянем, градусы: масштаб прямого кадра растёт как квадрат
#: 1/cos, на 50° край уже растянут в 2,4 раза против центра, а метке в центре достаётся всё меньше пикселей.
STRAIGHT_MAX_ANGLE_DEG = 50.0


# --------------------------------------------------------------------- YAML


def _fmt(values: Iterable[float]) -> str:
    return "[" + ", ".join(f"{float(v):.6f}" for v in values) + "]"


def camera_info_yaml(
    width: int,
    height: int,
    k: Sequence[Sequence[float]],
    d: Sequence[float],
    rms: Optional[float] = None,
    views: Optional[int] = None,
    camera_name: str = CAMERA_NAME,
    note: Optional[str] = None,
    model: str = "plumb_bob",
    straight: Optional[Sequence[Sequence[float]]] = None,
) -> str:
    """YAML для camera_info_manager (usb_cam ``camera_info_url``).

    ``P`` — камера кадра, который увидит apriltag_node: кадр ему выпрямляет кормушка
    ``ceiling_tag_feed.py``. У обычной линзы это та же K, ``P = [K | 0]``. У широкой — ``straight``,
    матрица с более коротким фокусом (:func:`straight_matrix`). ``R = I`` всегда.
    """
    k = np.asarray(k, dtype=float).reshape(3, 3)
    count = FISHEYE_COEFFICIENTS if model == FISHEYE_MODEL else 5
    d = list(np.asarray(d, dtype=float).ravel())
    if len(d) < count:
        d += [0.0] * (count - len(d))
    d = d[:count]
    p = np.hstack([k if straight is None else np.asarray(straight, dtype=float).reshape(3, 3), np.zeros((3, 1))])
    head = [f"# Калибровка {camera_name}: ceiling_calib.py calibrate, {time.strftime('%Y-%m-%d')}"]
    if rms is not None:
        head.append(f"# RMS ошибка репроекции: {rms:.3f} px, кадров с доской: {views}")
    if note:
        head.append(f"# {note}")
    lines = head + [
        f"image_width: {int(width)}",
        f"image_height: {int(height)}",
        f"camera_name: {camera_name}",
        "camera_matrix:",
        "  rows: 3",
        "  cols: 3",
        f"  data: {_fmt(k.ravel())}",
        f"distortion_model: {model}",
        "distortion_coefficients:",
        "  rows: 1",
        f"  cols: {count}",
        f"  data: {_fmt(d)}",
        "rectification_matrix:",
        "  rows: 3",
        "  cols: 3",
        f"  data: {_fmt(np.eye(3).ravel())}",
        "projection_matrix:",
        "  rows: 3",
        "  cols: 4",
        f"  data: {_fmt(p.ravel())}",
    ]
    return "\n".join(lines) + "\n"


# --------------------------------------------------------------------- PGM


def write_pgm(path: Path, mono: np.ndarray) -> None:
    """mono8 → бинарный PGM (P5): читается OpenCV, PIL и любым просмотрщиком."""
    h, w = mono.shape
    with open(path, "wb") as f:
        f.write(f"P5\n{w} {h}\n255\n".encode("ascii"))
        f.write(np.ascontiguousarray(mono, dtype=np.uint8).tobytes())


# --------------------------------------------------------------- calibrate


def board_points(cols: int, rows: int, square: float) -> np.ndarray:
    """Координаты внутренних углов доски в её плоскости (Z = 0), метры."""
    grid = np.zeros((rows * cols, 3), np.float32)
    grid[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square
    return grid


def canonical_order(img: np.ndarray, corners: np.ndarray, cols: int, rows: int) -> np.ndarray:
    """Одна нумерация углов на всех кадрах: клетка снаружи от угла 0 — тёмная.

    Детектор может начать сетку с любого из двух противоположных углов доски. Форму доски
    можно уточнять, только если номер угла означает одно и то же место листа на каждом
    кадре. Два варианта различимы по цвету клеток, когда доска не совпадает с собой при
    повороте на 180°: число внутренних углов по сторонам разной чётности (9×6 — да, 8×6 — нет).
    """
    import cv2

    grid = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2).astype(np.float32)
    homography, _ = cv2.findHomography(grid, corners.reshape(-1, 2))
    ii, jj = np.meshgrid(np.arange(-1, cols), np.arange(-1, rows))
    centers = np.stack([ii.ravel() + 0.5, jj.ravel() + 0.5], axis=1).astype(np.float32)
    px = np.round(cv2.perspectiveTransform(centers.reshape(-1, 1, 2), homography).reshape(-1, 2)).astype(int)
    h, w = img.shape
    inside = (px[:, 0] >= 0) & (px[:, 0] < w) & (px[:, 1] >= 0) & (px[:, 1] < h)
    luma = img[px[inside, 1], px[inside, 0]].astype(float)
    even = ((ii + jj) % 2 == 0).ravel()[inside]
    if luma[even].mean() < luma[~even].mean():
        return corners
    return corners[::-1].copy()


def find_corners(img: np.ndarray, cols: int, rows: int, sector: bool) -> Optional[np.ndarray]:
    """Углы доски (N×1×2, float32) или None.

    ``sector`` — секторный детектор OpenCV: точнее обычного и находит доску с дефектами
    печати, на которых обычный промахивается (съёмка 11.12.2026: 39 кадров против 35 из 40).
    """
    import cv2

    if sector:
        ok, corners = cv2.findChessboardCornersSB(img, (cols, rows), flags=cv2.CALIB_CB_ACCURACY)
        return canonical_order(img, corners.astype(np.float32), cols, rows) if ok else None
    ok, corners = cv2.findChessboardCorners(img, (cols, rows))
    if not ok:
        return None
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3)
    return cv2.cornerSubPix(img, corners, (5, 5), (-1, -1), crit)


def load_corners(images: Sequence[Path], cols: int, rows: int, sector: bool):
    """→ (имена кадров с доской, их углы, размер кадра)."""
    import cv2

    names, img_pts, size = [], [], None
    for path in images:
        img = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if img is None:
            print(f"  пропуск (не читается): {path.name}")
            continue
        if size is None:
            size = img.shape[::-1]
        elif img.shape[::-1] != size:
            raise SystemExit(f"{path.name}: размер {img.shape[::-1]} ≠ {size} — смешаны режимы камеры")
        corners = find_corners(img, cols, rows, sector)
        print(f"  {'доска' if corners is not None else 'нет  '}: {path.name}")
        if corners is not None:
            names.append(path.name)
            img_pts.append(corners)
    return names, img_pts, size


def solve(obj: np.ndarray, img_pts: Sequence[np.ndarray], size, cols: int, release_object: bool, distortion: str):
    """→ (rms, K, D, ошибка по кадрам).

    ``release_object`` — метод «освобождённого объекта» (Strobl, Hirzinger, 2011;
    ``cv2.calibrateCameraRO``): координаты углов на доске уточняются вместе с камерой,
    закреплены угол 0, правый верхний и высота последнего. Доска должна быть жёсткой.
    """
    import cv2

    flags = 0
    for name in DISTORTION_MODELS[distortion]:
        flags |= getattr(cv2, name)
    objs = [obj] * len(img_pts)
    if release_object:
        res = cv2.calibrateCameraROExtended(objs, img_pts, size, cols - 1, None, None, flags=flags)
    else:
        res = cv2.calibrateCameraExtended(objs, img_pts, size, None, None, flags=flags)
    return float(res[0]), res[1], res[2].ravel(), res[-1].ravel()


def solve_fisheye(obj: np.ndarray, img_pts: Sequence[np.ndarray], size):
    """Широкая линза → (rms, K, D из четырёх чисел, ошибка по кадрам). Доска считается плоской.

    Свободны k1 и k2, а k3 = k4 = 0. Проба на расчётных кадрах (линза 1,8 мм, угол 92°, лист ушёл из плоскости на
    3 мм): со всеми четырьмя луч у края кадра ошибается до 1,9°, с двумя - до 0,6°. Лишние коэффициенты подгоняют
    не линзу, а изгиб листа. На плоском листе разницы нет: 0,1–0,4°.
    """
    import cv2

    board = np.asarray(obj, dtype=np.float64).reshape(1, -1, 3)
    points = [np.asarray(p, dtype=np.float64).reshape(1, -1, 2) for p in img_pts]
    flags = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW
    flags |= cv2.fisheye.CALIB_FIX_K3 | cv2.fisheye.CALIB_FIX_K4
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-7)
    rms, k, d, rvecs, tvecs = cv2.fisheye.calibrate(
        [board] * len(points), points, size, None, None, flags=flags, criteria=criteria
    )
    per_view = []
    for seen, rvec, tvec in zip(points, rvecs, tvecs):
        again, _ = cv2.fisheye.projectPoints(board, rvec, tvec, k, d)
        per_view.append(float(np.sqrt(np.mean(np.sum((again.reshape(-1, 2) - seen[0]) ** 2, axis=1)))))
    return float(rms), k, np.asarray(d).ravel(), np.array(per_view)


def straight_matrix(k, d, size, max_angle_deg: float = STRAIGHT_MAX_ANGLE_DEG) -> np.ndarray:
    """Матрица камеры для выпрямленного кадра широкой линзы: тот же размер, фокус короче.

    Фокус берётся такой, чтобы середины всех четырёх сторон кадра остались в кадре, но длинная сторона не
    уходила дальше ``max_angle_deg`` от оси. Центр - в середине кадра. С прежней K от широкой линзы осталась
    бы середина: прямой кадр с тем же фокусом видит угол меньше.
    """
    import cv2

    width, height = size
    k = np.asarray(k, dtype=np.float64).reshape(3, 3)
    sides = np.array(
        [[[0.0, k[1, 2]], [width - 1.0, k[1, 2]], [k[0, 2], 0.0], [k[0, 2], height - 1.0]]], dtype=np.float64
    )
    rays = cv2.fisheye.undistortPoints(sides, k, np.asarray(d, dtype=np.float64).reshape(-1, 1)).reshape(-1, 2)
    across, down = float(np.abs(rays[:2, 0]).max()), float(np.abs(rays[2:, 1]).max())
    whole = min(width / 2.0 / across, height / 2.0 / down)
    focal = max(whole, max(width, height) / 2.0 / math.tan(math.radians(max_angle_deg)))
    return np.array([[focal, 0.0, (width - 1) / 2.0], [0.0, focal, (height - 1) / 2.0], [0.0, 0.0, 1.0]])


def calibrate(
    images: Sequence[Path],
    cols: int,
    rows: int,
    square: float,
    release_object: bool = False,
    distortion: str = "full",
    lens: str = "normal",
):
    """→ (width, height, K, D, rms, число кадров в расчёте). Нужен OpenCV."""
    if lens == "fisheye" and release_object:
        raise SystemExit(
            "--lens fisheye форму доски не уточняет: уберите --release-object. Лист, ушедший на 1–2 мм, даёт "
            "у широкой линзы ошибку луча 0,1–0,4° - для меток над станцией это доли сантиметра"
        )
    if release_object and (cols + rows) % 2 == 0:
        raise SystemExit(
            f"--release-object: доска {cols}×{rows} совпадает с собой при повороте на 180°, углы на кадрах "
            "не сопоставить. Нужна доска с числом внутренних углов разной чётности, например 9×6"
        )
    obj = board_points(cols, rows, square)
    names, img_pts, size = load_corners(images, cols, rows, sector=release_object or lens == "fisheye")
    if len(img_pts) < MIN_VIEWS:
        raise SystemExit(f"доска найдена на {len(img_pts)} кадрах, нужно ≥ {MIN_VIEWS}")

    def solved():
        if lens == "fisheye":
            return solve_fisheye(obj, img_pts, size)
        return solve(obj, img_pts, size, cols, release_object, distortion)

    rms, k, d, per_view = solved()
    median = float(np.median(per_view))
    limit = max(OUTLIER_VIEW_FACTOR * median, OUTLIER_VIEW_FLOOR)
    keep = [i for i, err in enumerate(per_view) if err <= limit]
    if MIN_VIEWS <= len(keep) < len(img_pts):
        for i in sorted(set(range(len(img_pts))) - set(keep)):
            print(f"  выброшен: {names[i]} — ошибка {per_view[i]:.2f} px при медиане по кадрам {median:.2f} px")
        img_pts = [img_pts[i] for i in keep]
        rms, k, d, per_view = solved()
    return size[0], size[1], k, d, rms, len(img_pts)


# ----------------------------------------------------------------- capture


def capture(out: Path, count: int, every: float, topic: str) -> int:  # pragma: no cover — нужен ROS
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from ceiling_tag_feed import to_mono8

    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node("ceiling_calib_capture")
    state = {"n": 0, "last": 0.0}

    def on_image(msg: Image) -> None:
        now = time.monotonic()
        if state["n"] >= count or now - state["last"] < every:
            return
        state["last"] = now
        mono = to_mono8(msg.encoding, bytes(msg.data), msg.width, msg.height, msg.step)
        path = out / f"ceiling_{state['n']:03d}.pgm"
        write_pgm(path, mono)
        state["n"] += 1
        print(f"[{state['n']}/{count}] {path} ({msg.width}×{msg.height}) — смените положение доски", flush=True)

    node.create_subscription(Image, topic, on_image, qos_profile_sensor_data)
    print(f"Жду кадры {topic}, сохраняю раз в {every:g} с в {out}", flush=True)
    try:
        while rclpy.ok() and state["n"] < count:
            rclpy.spin_once(node, timeout_sec=0.5)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


# -------------------------------------------------------------------- main


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("capture", help="сохранить кадры с камеры (в контейнере)")
    c.add_argument("--out", type=Path, default=Path("/tmp/ceiling_calib"))
    c.add_argument("--count", type=int, default=40)
    c.add_argument("--every", type=float, default=2.0, help="секунд между кадрами")
    c.add_argument("--topic", default="/ceiling_camera/image_raw")
    k = sub.add_parser("calibrate", help="посчитать калибровку по кадрам (нужен OpenCV)")
    k.add_argument("--images", type=Path, required=True)
    k.add_argument("--cols", type=int, required=True, help="внутренних углов по горизонтали")
    k.add_argument("--rows", type=int, required=True, help="внутренних углов по вертикали")
    k.add_argument("--square", type=float, required=True, help="сторона клетки, м")
    k.add_argument("--out", type=Path, default=Path("ceiling_camera.yaml"))
    k.add_argument(
        "--release-object",
        action="store_true",
        help="уточнять форму доски (лист на плите не идеально плоский); углы ищет секторный детектор",
    )
    k.add_argument(
        "--distortion",
        choices=sorted(DISTORTION_MODELS),
        default="full",
        help="свободные коэффициенты: full — k1 k2 p1 p2 k3, k1k2, k1 (для узкого угла обзора)",
    )
    k.add_argument(
        "--lens",
        choices=("normal", "fisheye"),
        default="normal",
        help="fisheye - широкая линза (1,8 мм): модель equidistant вместо plumb_bob, --distortion не нужен",
    )
    a = ap.parse_args(argv)
    if a.cmd == "capture":
        return capture(a.out, a.count, a.every, a.topic)
    files = sorted(p for p in a.images.iterdir() if p.suffix.lower() in (".pgm", ".png", ".jpg", ".jpeg"))
    w, h, kmat, d, rms, views = calibrate(files, a.cols, a.rows, a.square, a.release_object, a.distortion, a.lens)
    shape = 'уточнена (calibrateCameraRO)' if a.release_object else 'плоскость'
    note = f"Форма доски: {shape}; дисторсия: {a.distortion}"
    model, straight = "plumb_bob", None
    if a.lens == "fisheye":
        model, straight = FISHEYE_MODEL, straight_matrix(kmat, d, (w, h))
        note = f"Широкая линза: модель {model}; в projection_matrix - камера выпрямленного кадра"
    a.out.write_text(
        camera_info_yaml(w, h, kmat, d, rms, views, note=note, model=model, straight=straight), encoding="utf-8"
    )
    print(f"\n{w}×{h}: fx={kmat[0][0]:.1f} fy={kmat[1][1]:.1f} cx={kmat[0][2]:.1f} cy={kmat[1][2]:.1f}")
    print(f"D={np.round(d, 4).tolist()}  RMS={rms:.3f} px  кадров в расчёте: {views}")
    if straight is not None:
        angle = 2 * math.degrees(math.atan(w / 2 / straight[0][0]))
        print(f"Выпрямленный кадр: f={straight[0][0]:.1f} px, по длинной стороне {angle:.0f}°")
    print(f"Записано: {a.out}")
    if rms > 1.0:
        print("ВНИМАНИЕ: RMS > 1 px — переснимите (смаз, доска не плоская, мало наклонов)")
        if not a.release_object and a.lens == "normal":
            print("          Если лист закреплён на плите — пересчитайте те же кадры с --release-object")
    return 0


if __name__ == "__main__":
    sys.exit(main())
