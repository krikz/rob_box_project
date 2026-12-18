"""observe.py - наблюдение «понаблюдай» (#6158): вырезки по рамке, мозаика, вопрос визуальной модели - без ROS.

Владелец 17.12.2026 (ТГ 19:06-19:29Z): «курит ли человек» одним кадром не понять - сантехник на стенде затягивается
8-19 с из 42-секундного цикла; нужно наблюдение: серия кадров, вырезка по рамке с запасом, визуальная модель с вопросом
«курит или не курит», запись наблюдения видеофайлом.

Здесь чистая часть (ROS и сеть - в ``observe_node``):

* :func:`crop_rect` - вырезка по рамке: человек - рамка +25 % по ширине и высоте, лицо - ×2,5 вширь и от лба до груди
  (рука у рта, сигарета, дым);
* :func:`choose_target` - чья рамка: названный человек (его лицо по ``candidate_id``), иначе ближайший человек, иначе
  весь кадр;
* :class:`Observation` - кольцо вырезок раз в секунду и пачки для модели (мозаика до 12 вырезок раз в ~12 с), итог
  по ответам модели с ранним выходом на «да»;
* :func:`prompt`, :data:`SCHEMA`, :func:`parse_verdict` - вопрос модели и разбор её ответа;
* :func:`build_mosaic` - мозаика 4×3 с метками секунд (cv2 лениво: без него - честный ``None``).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

#: Запас вокруг рамки человека, доля ширины и высоты (с каждой стороны - половина).
PERSON_PAD = 0.25
#: Вырезка по рамке лица: ширина - ×2,5, вверх - одна высота лица от центра, вниз - две (рука у рта, грудь).
FACE_WIDTH_X = 2.5
FACE_UP_H = 1.0
FACE_DOWN_H = 2.0
#: Шаг вырезок, с, и пачка для модели: не реже раза в ``BATCH_S`` секунд и не больше ``BATCH_MAX`` вырезок.
SAMPLE_PERIOD_S = 1.0
BATCH_S = 12.0
BATCH_MAX = 12
#: Мозаика: колонок, строк, сторона плитки, качество JPEG.
MOSAIC_COLS = 4
MOSAIC_ROWS = 3
TILE_PX = 320
JPEG_QUALITY = 80
#: Окно наблюдения по умолчанию и пределы, с: цикл сантехника на стенде - 42 с.
DEFAULT_SECONDS = 45.0
SECONDS_RANGE = (10.0, 90.0)

ANSWER_YES = "yes"
ANSWER_NO = "no"
ANSWER_UNCLEAR = "unclear"
ANSWERS: Tuple[str, ...] = (ANSWER_YES, ANSWER_NO, ANSWER_UNCLEAR)

KIND_FACE = "face"
KIND_PERSON = "person"
KIND_FRAME = "frame"

Rect = Tuple[int, int, int, int]

#: Схема ответа модели (JSON Schema для ``response_format``).
SCHEMA: Dict[str, Any] = {
    "type": "object",
    "properties": {
        "answer": {"type": "string", "enum": list(ANSWERS)},
        "frame": {"type": "integer"},
        "evidence": {"type": "string"},
    },
    "required": ["answer", "evidence"],
    "additionalProperties": False,
}


def clamp_seconds(value: Any) -> float:
    """Окно наблюдения из аргумента: число в :data:`SECONDS_RANGE`, мусор - :data:`DEFAULT_SECONDS`."""
    try:
        seconds = float(value)
    except (TypeError, ValueError):
        return DEFAULT_SECONDS
    if math.isnan(seconds):
        return DEFAULT_SECONDS
    low, high = SECONDS_RANGE
    return min(high, max(low, seconds))


@dataclass(frozen=True)
class Box:
    """Рамка в пикселях кадра: центр и размер."""

    cx: float
    cy: float
    w: float
    h: float


def _clip(x0: float, y0: float, x1: float, y1: float, image_wh: Tuple[int, int]) -> Optional[Rect]:
    width, height = image_wh
    left, top = max(0, int(round(x0))), max(0, int(round(y0)))
    right, bottom = min(int(width), int(round(x1))), min(int(height), int(round(y1)))
    if right - left < 2 or bottom - top < 2:
        return None
    return left, top, right, bottom


def crop_rect(box: Box, image_wh: Tuple[int, int], kind: str) -> Optional[Rect]:
    """Вырезка ``(x0, y0, x1, y1)`` по рамке с запасом, в пределах кадра; пустая - ``None``."""
    if kind == KIND_FACE:
        half_w = box.w * FACE_WIDTH_X / 2.0
        return _clip(box.cx - half_w, box.cy - box.h * FACE_UP_H, box.cx + half_w, box.cy + box.h * FACE_DOWN_H,
                     image_wh)
    half_w = box.w * (1.0 + PERSON_PAD) / 2.0
    half_h = box.h * (1.0 + PERSON_PAD) / 2.0
    return _clip(box.cx - half_w, box.cy - half_h, box.cx + half_w, box.cy + half_h, image_wh)


def _box(item: Dict[str, Any]) -> Box:
    cx, cy, w, h = (float(v) for v in item["bbox"])
    return Box(cx, cy, w, h)


def _matches(candidate_id: str, ids: Iterable[str]) -> bool:
    return bool(candidate_id) and any(candidate_id.startswith(str(i)) for i in ids if i)


def choose_target(observations: Sequence[Dict[str, Any]], ids: Sequence[str] = ()) -> Tuple[str, Optional[Box]]:
    """Чья рамка: ``(вид, рамка)``. ``ids`` - id записей лиц названного человека.

    Названный - только его лицо (рамку тела к лицу без глубины не привязать надёжно); безымянный запрос -
    ближайший человек (самая высокая рамка), без людей - самое крупное лицо; никого - весь кадр.
    """
    faces = [o for o in observations if o.get("class_name") == KIND_FACE]
    if ids:
        named = [o for o in faces if _matches(str(o.get("candidate_id") or ""), ids)]
        if named:
            return KIND_FACE, _box(max(named, key=lambda o: float(o["bbox"][3])))
        return KIND_FRAME, None
    people = [o for o in observations if o.get("class_name") == KIND_PERSON]
    if people:
        return KIND_PERSON, _box(max(people, key=lambda o: float(o["bbox"][3])))
    if faces:
        return KIND_FACE, _box(max(faces, key=lambda o: float(o["bbox"][3])))
    return KIND_FRAME, None


def face_of_target(observations: Sequence[Dict[str, Any]], box: Optional[Box]) -> str:
    """Id записи лица цели на кадре: узнанное лицо (``candidate_id``), чей центр внутри рамки цели - лица или тела
    (несколько - самое крупное); рамки нет или лица не узнаны - пусто. Нужен итогу: за кем наблюдал (стенд 18.12
    04:15Z: доклад «лицо есть в базе, но без имени» - кличку узнать было неоткуда)."""
    if box is None:
        return ""
    inside = [
        o for o in observations
        if o.get("class_name") == KIND_FACE and o.get("candidate_id")
        and abs(float(o["bbox"][0]) - box.cx) <= box.w / 2.0 and abs(float(o["bbox"][1]) - box.cy) <= box.h / 2.0
    ]
    if not inside:
        return ""
    return str(max(inside, key=lambda o: float(o["bbox"][3]))["candidate_id"])


@dataclass
class Sample:
    """Вырезка наблюдения: секунда от начала, JPEG, чья рамка, id записи лица цели (если лицо узнано)."""

    t: float
    jpeg: bytes
    kind: str
    face_id: str = ""


@dataclass
class Verdict:
    """Ответ модели на пачку."""

    answer: str
    frame_t: Optional[float]
    evidence: str
    batch: int


@dataclass
class Observation:
    """Наблюдение: вырезки раз в секунду, пачки для модели, итог с ранним выходом на «да»."""

    question: str
    seconds: float = DEFAULT_SECONDS
    batch_s: float = BATCH_S
    samples: List[Sample] = field(default_factory=list)
    verdicts: List[Verdict] = field(default_factory=list)
    _sent: int = 0
    _last_batch_t: float = 0.0

    def add(self, sample: Sample) -> None:
        self.samples.append(sample)

    def pending(self) -> List[Sample]:
        return self.samples[self._sent:]

    def batch_due(self, now_s: float) -> bool:
        """Пора спросить модель: набралась мозаика, вышел шаг пачки или вышло окно (есть что спросить)."""
        waiting = self.pending()
        if not waiting:
            return False
        return len(waiting) >= BATCH_MAX or now_s - self._last_batch_t >= self.batch_s or now_s >= self.seconds

    def take_batch(self, now_s: float) -> List[Sample]:
        """Всё накопленное с прошлой пачки; больше мозаики (модель думала дольше шага пачки) - равномерно по
        времени, первая и последняя вырезки - в пачке: хвост не теряет начало."""
        batch = self.pending()
        if len(batch) > BATCH_MAX:
            last = len(batch) - 1
            batch = [batch[round(i * last / (BATCH_MAX - 1))] for i in range(BATCH_MAX)]
        self._sent = len(self.samples)
        self._last_batch_t = now_s
        return batch

    def record(self, verdict: Verdict) -> None:
        self.verdicts.append(verdict)

    def done(self, now_s: float) -> bool:
        return any(v.answer == ANSWER_YES for v in self.verdicts) or (now_s >= self.seconds and not self.pending())

    def result(self) -> Dict[str, Any]:
        """Итог: «да» - первый ответ «да»; «нет» - хоть одна пачка «нет» и ни одной «да»; иначе «не видно»."""
        yes = [v for v in self.verdicts if v.answer == ANSWER_YES]
        no = [v for v in self.verdicts if v.answer == ANSWER_NO]
        chosen = yes[0] if yes else (no[-1] if no else (self.verdicts[-1] if self.verdicts else None))
        answer = ANSWER_YES if yes else (ANSWER_NO if no else ANSWER_UNCLEAR)
        return {
            "question": self.question,
            "answer": answer,
            "at_s": None if chosen is None or chosen.frame_t is None else round(chosen.frame_t, 1),
            "evidence": "" if chosen is None else chosen.evidence,
            "frames": len(self.samples),
            "batches": len(self.verdicts),
            "kinds": sorted({s.kind for s in self.samples}),
            **self.face(),
        }

    def face(self) -> Dict[str, Any]:
        """За кем наблюдал: самое частое узнанное лицо цели (``face_id``) и на скольких вырезках оно было."""
        counts: Dict[str, int] = {}
        for sample in self.samples:
            if sample.face_id:
                counts[sample.face_id] = counts.get(sample.face_id, 0) + 1
        if not counts:
            return {"face_id": None, "face_samples": 0}
        face_id = max(sorted(counts), key=lambda key: counts[key])
        return {"face_id": face_id, "face_samples": counts[face_id]}


def labels(batch: Sequence[Sample]) -> List[int]:
    """Метки плиток мозаики - целые секунды наблюдения."""
    return [int(round(s.t)) for s in batch]


def prompt(question: str, marks: Sequence[int]) -> str:
    """Вопрос модели: что на мозаике и как отвечать."""
    return (
        "Перед тобой мозаика кадров с камеры робота: вырезки вокруг одного и того же человека или места, слева "
        "направо и сверху вниз по времени; в углу каждой плитки - секунда наблюдения "
        f"({', '.join(str(m) for m in marks)}). Вопрос: {question.strip()} "
        "Ответь answer=yes, если хотя бы на одной плитке это видно явно; answer=no, если человек виден хорошо и этого "
        "нет; answer=unclear, если не разглядеть. frame - секунда плитки, где видно лучше всего (или -1). evidence - "
        "что именно видно, по-русски, одной фразой до 120 знаков."
    )


def parse_verdict(text: str, marks: Sequence[int], batch_index: int) -> Verdict:
    """Ответ модели → :class:`Verdict`; кривой ответ - «не видно» с причиной."""
    try:
        data = json.loads(text)
    except (TypeError, ValueError):
        return Verdict(ANSWER_UNCLEAR, None, "ответ модели не JSON", batch_index)
    if not isinstance(data, dict):
        return Verdict(ANSWER_UNCLEAR, None, "ответ модели не объект", batch_index)
    answer = str(data.get("answer", "")).strip().lower()
    if answer not in ANSWERS:
        answer = ANSWER_UNCLEAR
    frame = data.get("frame")
    frame_t = float(frame) if isinstance(frame, (int, float)) and int(frame) in set(marks) else None
    evidence = " ".join(str(data.get("evidence", "")).split())[:160]
    return Verdict(answer, frame_t, evidence, batch_index)


def build_mosaic(batch: Sequence[Sample], cols: int = MOSAIC_COLS, rows: int = MOSAIC_ROWS,
                 tile: int = TILE_PX) -> Optional[bytes]:
    """JPEG-мозаика плиток по порядку с меткой секунды или ``None`` (нет cv2, битые снимки, пусто)."""
    if not batch:
        return None
    try:
        import cv2  # noqa: PLC0415 - тяжёлая зависимость только для мозаики
        import numpy as np  # noqa: PLC0415

        canvas = np.zeros((rows * tile, cols * tile, 3), np.uint8)
        for index, sample in enumerate(list(batch)[: cols * rows]):
            cell = _tile(cv2, np, sample, tile)
            row, col = divmod(index, cols)
            canvas[row * tile:(row + 1) * tile, col * tile:(col + 1) * tile] = cell
        ok, buffer = cv2.imencode(".jpg", canvas, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        return buffer.tobytes() if ok else None
    except Exception:  # noqa: BLE001 - нет cv2 или битый снимок: честный отказ, не пустая мозаика
        return None


def _tile(cv2: Any, np: Any, sample: Sample, tile: int) -> Any:
    """Плитка: снимок, вписанный в квадрат без искажения, и метка секунды в углу."""
    cell = np.zeros((tile, tile, 3), np.uint8)
    image = cv2.imdecode(np.frombuffer(sample.jpeg, np.uint8), cv2.IMREAD_COLOR)
    if image is not None:
        height, width = image.shape[:2]
        scale = min(tile / width, tile / height)
        size = (max(1, int(width * scale)), max(1, int(height * scale)))
        image = cv2.resize(image, size, interpolation=cv2.INTER_AREA)
        top, left = (tile - size[1]) // 2, (tile - size[0]) // 2
        cell[top:top + size[1], left:left + size[0]] = image
    mark = f"{int(round(sample.t))}s"
    cv2.rectangle(cell, (0, 0), (18 + 14 * len(mark), 30), (0, 0, 0), -1)
    cv2.putText(cell, mark, (6, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
    return cell


def encode_crop(rgb: Any, rect: Optional[Rect], max_side: int = 640) -> Optional[bytes]:
    """JPEG вырезки из RGB-кадра (``rect`` нет - весь кадр), не больше ``max_side`` по длинной стороне."""
    try:
        import cv2  # noqa: PLC0415

        part = rgb if rect is None else rgb[rect[1]:rect[3], rect[0]:rect[2]]
        height, width = part.shape[:2]
        scale = min(1.0, max_side / float(max(height, width)))
        if scale < 1.0:
            part = cv2.resize(part, (max(1, int(width * scale)), max(1, int(height * scale))),
                              interpolation=cv2.INTER_AREA)
        ok, buffer = cv2.imencode(".jpg", cv2.cvtColor(part, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 85])
        return buffer.tobytes() if ok else None
    except Exception:  # noqa: BLE001 - битый кадр или нет cv2: эту секунду пропускаем
        return None
