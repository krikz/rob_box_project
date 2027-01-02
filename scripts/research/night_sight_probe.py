#!/usr/bin/env python3
"""Что робот увидит на тёмных кадрах с ночным зрением и без него (#7610).

Кадры - любые снимки из папки, лучше всего с камеры робота ночью. Сети - те же, что на роботе (набор моделей Hailo),
скрипт скачает их сам. Считает правила из ``rob_box_perception.night_sight``, а не свои::

    pip install onnxruntime ai-edge-litert opencv-python-headless numpy
    python scripts/research/night_sight_probe.py кадры/ --sheet лист.png

На каждый кадр - строка: яркость, сколько лиц и людей назвал бы робот сейчас и с ``NIGHT_SIGHT=true``. На листе -
осветлённые кадры: что видно и сейчас - жёлтым, что только с ночным зрением - голубым.
"""

from __future__ import annotations

import argparse
import io
import sys
import urllib.request
import zipfile
from pathlib import Path
from typing import Any, Dict, List

import cv2
import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(REPO / "src" / name) for name in ("rob_box_perception", "rob_box_nav_common")]

from rob_box_perception import night_sight  # noqa: E402
from rob_box_perception.face_recognition import (  # noqa: E402
    DEFAULT_CROP_MARGIN,
    DEFAULT_MIN_CROP_CONTRAST,
    DEFAULT_MIN_CROP_MEAN,
    Limits,
    _in_sight,
)
from rob_box_perception.vision_face_loader import RetinaFaceLoader, _post_process_faces  # noqa: E402

ZOO = "https://hailo-model-zoo.s3.eu-west-2.amazonaws.com/"
PEOPLE = "ObjectDetection/Detection-COCO/yolo/yolov8n/2023-01-30/yolov8n.zip"
FACES = "FaceDetection/retinaface_mobilenet_v1_hd/2023-07-18/retinaface_mobilenet_v1_hd.zip"
#: Пороги узлов на роботе: docker/vision/config/hailo_models.yaml.
LEAST_FACE, LEAST_PERSON = 0.6, 0.5
GATES = Limits(mean=DEFAULT_MIN_CROP_MEAN, contrast=DEFAULT_MIN_CROP_CONTRAST, sharpness=0.0, detail=0.0)


def model(path: str, suffix: str, cache: Path) -> Path:
    """Файл сети из набора Hailo; скачанный - из папки ``cache``."""
    folder = cache / Path(path).stem
    if not folder.exists():
        with urllib.request.urlopen(ZOO + path, timeout=120) as reply:
            zipfile.ZipFile(io.BytesIO(reply.read())).extractall(folder)
    return next(folder.rglob(f"*{suffix}"))


class Nets:
    """Обе сети на процессоре ПК."""

    def __init__(self, cache: Path) -> None:
        import onnxruntime
        from ai_edge_litert.interpreter import Interpreter

        self._people = onnxruntime.InferenceSession(str(model(PEOPLE, ".onnx", cache)))
        self._faces = Interpreter(str(model(FACES, ".tflite", cache)), num_threads=4)
        self._faces.allocate_tensors()

    def faces(self, rgb: Any, night: bool) -> List[Dict[str, Any]]:
        """Лица, о которых сказал бы узел."""
        tensor, letterbox = RetinaFaceLoader("", lift=night)._preprocess(rgb)
        # Сеть ждёт BGR без среднего; на роботе это делает сам чип.
        ready = (tensor[..., ::-1].astype(np.float32) - (104.0, 117.0, 123.0)).astype(np.float32)
        self._faces.set_tensor(self._faces.get_input_details()[0]["index"], ready)
        self._faces.invoke()
        tables = [self._faces.get_tensor(one["index"])[0] for one in self._faces.get_output_details()]
        found = _post_process_faces(tables, "", LEAST_FACE, 0.45, letterbox)
        return _in_sight(found, rgb, DEFAULT_CROP_MARGIN, GATES, night_sight.SURE_FACE if night else None)[0]

    def people(self, rgb: Any) -> List[Dict[str, Any]]:
        """Все, в ком детектор хоть немного видит человека."""
        high, wide = rgb.shape[:2]
        side = max(high, wide)
        square = np.full((side, side, 3), 114, np.uint8)
        square[:high, :wide] = rgb
        ready = cv2.resize(square, (640, 640)).astype(np.float32).transpose(2, 0, 1)[None] / 255.0
        answer = self._people.run(None, {"images": ready})[0][0].T
        boxes = answer[:, :4] * (side / 640.0)
        corners = np.concatenate([boxes[:, :2] - boxes[:, 2:] / 2.0, boxes[:, 2:]], axis=1)
        kept = cv2.dnn.NMSBoxes(corners.tolist(), answer[:, 4].tolist(), 0.2, 0.7)
        return [
            {
                "class_name": "person",
                "confidence": float(answer[index, 4]),
                "bbox_cx": boxes[index, 0] / wide,
                "bbox_cy": boxes[index, 1] / high,
                "bbox_w": boxes[index, 2] / wide,
                "bbox_h": boxes[index, 3] / high,
            }
            for index in np.array(kept).reshape(-1)
        ]


def marked(rgb: Any, now: List[Dict[str, Any]], night: List[Dict[str, Any]]) -> Any:
    """Осветлённый кадр с рамками."""
    view = night_sight.lifted(rgb).copy()
    high, wide = view.shape[:2]
    for events, colour in ((night, (0, 220, 255)), (now, (255, 210, 0))):
        for one in events:
            left, top = (one["bbox_cx"] - one["bbox_w"] / 2) * wide, (one["bbox_cy"] - one["bbox_h"] / 2) * high
            right, bottom = left + one["bbox_w"] * wide, top + one["bbox_h"] * high
            cv2.rectangle(view, (int(left), int(top)), (int(right), int(bottom)), colour, 3)
    return cv2.resize(view, (480, 270))


def main() -> int:
    parser = argparse.ArgumentParser(description="Что робот увидит в темноте с ночным зрением и без него")
    parser.add_argument("folder", type=Path)
    parser.add_argument("--sheet", type=Path, help="куда положить лист с рамками")
    parser.add_argument("--cache", type=Path, default=Path.home() / ".cache" / "rob_box_night_sight")
    args = parser.parse_args()
    nets, tiles, total = Nets(args.cache), [], np.zeros(4, int)
    print(f"{'кадр':32} {'яркость':>7}  лиц сейчас/ночью  людей сейчас/ночью")
    for path in sorted(args.folder.iterdir()):
        bgr = cv2.imdecode(np.fromfile(path, np.uint8), cv2.IMREAD_COLOR) if path.is_file() else None
        if bgr is None:
            continue
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        light, people = night_sight.brightness(rgb), nets.people(rgb)
        now = [nets.faces(rgb, night=False), night_sight.believed(people, LEAST_PERSON, 1.0)]
        night = [nets.faces(rgb, night=True), night_sight.believed(people, LEAST_PERSON, light)]
        counts = [len(now[0]), len(night[0]), len(now[1]), len(night[1])]
        total += counts
        print(f"{path.name[:32]:32} {100 * light:6.0f}%  {counts[0]:6}/{counts[1]:<6}     {counts[2]:6}/{counts[3]:<6}")
        tiles.append(marked(rgb, sum(now, []), sum(night, [])))
    print(f"{'всего':32} {'':7}  {total[0]:6}/{total[1]:<6}     {total[2]:6}/{total[3]:<6}")
    if args.sheet and tiles:
        tiles += [np.zeros((270, 480, 3), np.uint8)] * (-len(tiles) % 4)
        sheet = np.vstack([np.hstack(tiles[index : index + 4]) for index in range(0, len(tiles), 4)])
        cv2.imencode(args.sheet.suffix, cv2.cvtColor(sheet, cv2.COLOR_RGB2BGR))[1].tofile(args.sheet)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
