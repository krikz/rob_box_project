"""Перемена во внешности знакомого: прошлый снимок лица против нынешнего (rob_box_project#6101).

Шифу 17.12: «чтобы он оценивал, в чём я пришёл, и сделал комплимент… сравнивал мою последнюю фотку с текущей
встречей»; 10:07Z — для всех знакомых, когда что-то поменялось: причёска, очки, усы. Про кожу, вес и здоровье робот
не говорит (решение в #6101, проверка — ``rob_box_dialog.meeting.look_remark_ok``).

Один вызов vision-LLM на встречу знакомого: картинка «было | сейчас» (два кропа лица рядом) и узкая схема ответа.
Снимки — только кропы лица, что уже лежат в базе (ADR-0123 §4.2); полного кадра нет. Модуль чистый: решение и
проверка здесь, вызов модели и очередь реплик — у ``face_epithet``.
"""

from __future__ import annotations

import json
from typing import Any, Dict, List, Optional, Tuple

from rob_box_dialog.meeting import look_remark_ok

#: Прошлый снимок должен быть не моложе этого (с): в пределах дня меняться почти нечему, а вызов модели платный.
LOOK_MIN_GAP_S = 6 * 3600.0
#: Высота каждой половины картинки «было | сейчас», px.
LOOK_HEIGHT_PX = 224

#: Что модель может назвать переменой: только то, что человек меняет сам.
LOOK_WHAT = ("причёска", "очки", "борода и усы", "одежда", "головной убор", "украшения", "нет")

LOOK_SCHEMA: Dict[str, Any] = {
    "type": "object",
    "properties": {
        "changed": {"type": "boolean"},
        "what": {"type": "string", "enum": list(LOOK_WHAT)},
        "remark": {"type": "string"},
        "sure": {"type": "boolean"},
    },
    "required": ["changed", "what", "remark", "sure"],
}

LOOK_PROMPT = (
    "На картинке два снимка лица одного человека: слева — прошлая встреча, справа — сегодня. "
    "Сравни только то, что человек меняет сам: причёску, очки, бороду или усы, одежду у ворота, головной убор, "
    "украшения. Никогда не пиши про кожу, вес, здоровье, усталость, возраст. "
    "Перемена — только то, что видно без сомнений: очки или головной убор появились или пропали, борода или усы "
    "отросли или сбриты, совсем другая длина или цвет волос, другая одежда. Другой свет, ракурс, резкость, обрезка "
    "кадра, оттенок камеры, выражение лица — не перемена. Сомневаешься — перемены нет. "
    "Если заметной перемены нет или снимки плохие — changed=false, what=\"нет\", remark=\"\", sure=false. "
    "sure=true — только если перемену увидел бы любой, кто сравнит эти два снимка. "
    "Если перемена есть — remark: одна короткая доброжелательная фраза робота этому человеку, до 60 знаков, по-русски, "
    "без имени и без вопроса, например «Новая стрижка — тебе идёт!» или «Очки новые? Отлично смотрятся!». "
    "Ответ — только JSON по схеме, без пояснений."
)


def before_after_jpeg(before: bytes, now: bytes, height: int = LOOK_HEIGHT_PX) -> Optional[bytes]:
    """Два JPEG-кропа лица → один JPEG «было | сейчас» одной высоты. Нет cv2 или кроп не читается — ``None``."""
    try:
        import cv2  # type: ignore[import-not-found]
        import numpy as np
    except ImportError:
        return None
    halves = []
    for data in (before, now):
        image = cv2.imdecode(np.frombuffer(data or b"", dtype=np.uint8), cv2.IMREAD_COLOR) if data else None
        if image is None or image.size == 0:
            return None
        scale = height / float(image.shape[0])
        halves.append(cv2.resize(image, (max(1, int(round(image.shape[1] * scale))), height)))
    gap = np.zeros((height, 8, 3), dtype=np.uint8)
    ok, buf = cv2.imencode(".jpg", np.hstack([halves[0], gap, halves[1]]), [int(cv2.IMWRITE_JPEG_QUALITY), 85])
    return buf.tobytes() if ok else None


def parse_look(raw: Any) -> Optional[str]:
    """Ответ модели (строка JSON или dict) → реплика или ``None``: перемены нет, модель не уверена (``sure``), ответ
    не по схеме, реплика не прошла ``look_remark_ok`` (длина, одна строка, темы кожи, веса и здоровья)."""
    if isinstance(raw, str):
        try:
            raw = json.loads(raw)
        except ValueError:
            return None
    if not isinstance(raw, dict) or raw.get("changed") is not True or raw.get("sure") is not True:
        return None
    if raw.get("what") not in LOOK_WHAT or raw.get("what") == "нет":
        return None
    remark = str(raw.get("remark") or "").strip()
    return remark if look_remark_ok(remark) else None


def remark_events(namer: Any, detections: Optional[List[Dict[str, Any]]],
                  camera: str) -> Tuple[List[Dict[str, Any]], str]:
    """Готовые реплики неймера (``drain_remarks``) → маркеры ``encounter: "remark"`` без рамки, и камера для следующего
    раза (камера последних детекций: у маркера реплики своей рамки и кадра нет).

    Маркер уходит в тот же топик событий лица, что маркер Встречи: диалог скажет его продолжением приветствия.
    """
    if detections:
        camera = str(detections[0].get('source_camera') or camera)
    drain = getattr(namer, 'drain_remarks', None)
    ready = drain() if callable(drain) else []
    events = [
        {
            'source_camera': camera,
            'event_type': 'face',
            'class_name': 'face',
            'class_id': -1,
            'confidence': 1.0,
            'bbox_cx': 0.0,
            'bbox_cy': 0.0,
            'bbox_w': -1.0,
            'bbox_h': -1.0,
            'attributes_json': json.dumps(
                {'encounter': 'remark', 'person_id': person_id, 'name': name, 'remark': remark}, ensure_ascii=False,
            ),
        }
        for person_id, name, remark in ready
    ]
    return events, camera


__all__ = ["LOOK_HEIGHT_PX", "LOOK_MIN_GAP_S", "LOOK_PROMPT", "LOOK_SCHEMA", "LOOK_WHAT", "before_after_jpeg",
           "parse_look", "remark_events"]
