"""read_text.py - «что тут написано?» (#7302): самый резкий кадр, вопрос визуальной модели, разбор ответа - без ROS.

Владелец 26.12.2026 (Telegram, 20:21Z) на «робот читает таблички»: «да, это должно быть как-то в контексте ну или в
карте где такое было написано». Кадр - передняя камера, 1280×720; модель - та же облачная, что у «понаблюдай» и кличек
(``vision_llm``). Проба 26.12 на рисованных кадрах: MiniMax-M4 читает буквы от 8 пикселей (3 см с двух метров - 14
пикселей), рамки точные до 1 % кадра, на кадре без надписей отвечает пустым списком; 3-16 с, 0,15-0,45 цента.

* :func:`sharpest` - из кадров за :data:`FRAMES_WINDOW_S` берём самый резкий: робот или лист в руках могли дрогнуть;
* :func:`prompt`, :data:`SCHEMA`, :func:`parse_texts` - вопрос модели и разбор ответа;
* :class:`TextReader` - одно чтение: кадр, модель, итог словарём для темы результата.
"""

from __future__ import annotations

import json
import time
from typing import Any, Callable, Dict, List, Optional, Sequence

from .observe import encode_crop
from .observe_runner import (
    REASON_BUDGET,
    REASON_CAMERA_SILENT,
    REASON_NO_MODEL,
    Archive,
    Describe,
    Frame,
)

#: Сколько собираем кадры, с: камера даёт 5 кадров в секунду, смазанный один из пяти-шести роли не играет.
FRAMES_WINDOW_S = 1.0
FRAMES_POLL_S = 0.05
#: Кадр уходит модели целиком: уменьшенный теряет мелкие буквы.
FRAME_MAX_SIDE = 1280
#: Надписей в ответе и знаков в одной - не больше: витрина или газета вслух всё равно не читается.
TEXTS_MAX = 20
TEXT_MAX_CHARS = 300
PLACE_MAX_CHARS = 60
WHAT_MAX_CHARS = 120
#: Рамка в ответе модели - в тысячных долях ширины и высоты кадра.
BOX_SCALE = 1000

#: Модель ответила не по схеме, не ответила вовсе (сеть, срок) - причины отказа.
REASON_BAD_ANSWER = "vlm_bad_answer"
REASON_MODEL_FAILED = "vlm_failed"
REASON_NO_FRAME = "frame_encode_failed"

#: Схема ответа модели.
SCHEMA: Dict[str, Any] = {
    "type": "object",
    "properties": {
        "texts": {
            "type": "array",
            "items": {
                "type": "object",
                "properties": {
                    "text": {"type": "string"},
                    "place": {"type": "string"},
                    "box": {"type": "array", "items": {"type": "integer"}, "minItems": 4, "maxItems": 4},
                },
                "required": ["text", "place", "box"],
            },
        },
    },
    "required": ["texts"],
}


def prompt(what: str = "") -> str:
    """Вопрос модели; ``what`` - что именно спросил человек («табличка на двери»), пусто - всё, что видно."""
    asked = " ".join(str(what or "").split())[:WHAT_MAX_CHARS]
    first = (
        f"Человек спросил про это: «{asked}». Такую надпись поставь первой, остальные - после неё. " if asked else ""
    )
    return (
        "Это кадр с камеры робота. Перепиши надписи, которые на нём видны: таблички, вывески, ценники, экраны, листы "
        f"бумаги, подписи на коробках. {first}"
        "Пиши дословно, на языке надписи, с цифрами и знаками; строки одной таблички соединяй пробелом. Слова на "
        "табличках бывают редкими: ставь ровно те буквы, что видишь, а не похожее привычное слово. Букву, которую не "
        "разобрать, замени на «?». Букв не видно совсем - такую надпись не пиши. Надписей нет - пустой список. "
        "place - на чём написано, по-русски, два-четыре слова: «табличка на двери», «коробка слева». "
        f"box - рамка надписи [x0, y0, x1, y1] в долях ширины и высоты кадра, от 0 до {BOX_SCALE}."
    )


def _box(raw: Any) -> Optional[List[float]]:
    """Рамка модели → доли кадра ``[x0, y0, x1, y1]``; кривая - ``None`` (надпись остаётся, места у неё нет)."""
    if not isinstance(raw, (list, tuple)) or len(raw) != 4:
        return None
    try:
        x0, y0, x1, y1 = (min(1.0, max(0.0, float(value) / BOX_SCALE)) for value in raw)
    except (TypeError, ValueError):
        return None
    return [x0, y0, x1, y1] if x1 > x0 and y1 > y0 else None


def parse_texts(answer: str) -> Optional[List[Dict[str, Any]]]:
    """Ответ модели → надписи ``{"text", "place", "box"}`` в её порядке; ответ не по схеме - ``None``.

    Пустые и одни «?» отбрасываем, повтор одной надписи на одном месте - тоже: модель иногда пишет её дважды.
    """
    try:
        data = json.loads(answer)
    except (TypeError, ValueError):
        return None
    listed = data.get("texts") if isinstance(data, dict) else None
    if not isinstance(listed, list):
        return None
    texts: List[Dict[str, Any]] = []
    for item in listed:
        if not isinstance(item, dict):
            continue
        written = " ".join(str(item.get("text") or "").split())[:TEXT_MAX_CHARS]
        if not any(char.isalnum() for char in written):
            continue
        row = {
            "text": written,
            "place": " ".join(str(item.get("place") or "").split())[:PLACE_MAX_CHARS],
            "box": _box(item.get("box")),
        }
        if row not in texts:
            texts.append(row)
    return texts[:TEXTS_MAX]


def sharpness(rgb: Any) -> float:
    """Резкость кадра: дисперсия лапласиана яркости. Смаз её роняет."""
    import cv2  # noqa: PLC0415 - тяжёлая зависимость, есть в образе узла

    return float(cv2.Laplacian(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY), cv2.CV_64F).var())


def sharpest(frames: Sequence[Frame]) -> Frame:
    """Самый резкий кадр из собранных (не пустых)."""
    return max(frames, key=lambda frame: sharpness(frame[0]))


class TextReader:
    """Одно чтение: собрать кадры, выбрать резкий, спросить модель, вернуть итог."""

    def __init__(
        self,
        frame: Callable[[], Optional[Frame]],
        describe: Optional[Describe],
        budget: Any,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
        wall: Callable[[], float] = time.time,
        log: Callable[[str], None] = print,
    ) -> None:
        self._frame = frame
        self._describe = describe
        self._budget = budget
        self._clock = clock
        self._sleep = sleep
        self._wall = wall
        self._log = log

    def run(self, request: Dict[str, Any], archive: Optional[Archive]) -> Dict[str, Any]:
        """Прочитать по запросу ``{what}``; итог - словарь для темы результата: ``texts`` либо ``reason``."""
        if self._describe is None:
            return {"ok": False, "reason": REASON_NO_MODEL}
        frames = self._collect()
        if not frames:
            return {"ok": False, "reason": REASON_CAMERA_SILENT}
        chosen = sharpest(frames)
        jpeg = encode_crop(chosen[0], None, max_side=FRAME_MAX_SIDE)
        if jpeg is None:
            return {"ok": False, "reason": REASON_NO_FRAME}
        if not self._budget.try_acquire(self._wall()):
            return {"ok": False, "reason": REASON_BUDGET}
        result = {**self._ask(jpeg, str(request.get("what") or "")), "stamp": chosen[2], "frames": len(frames)}
        self._keep(result, archive, jpeg)
        return result

    def _collect(self) -> List[Frame]:
        """Разные кадры за окно; камера молчит - пусто."""
        frames: List[Frame] = []
        deadline = self._clock() + FRAMES_WINDOW_S
        while True:
            frame = self._frame()
            if frame is not None and (not frames or frame[2] != frames[-1][2]):
                frames.append(frame)
            if self._clock() >= deadline:
                return frames
            self._sleep(FRAMES_POLL_S)

    def _ask(self, jpeg: bytes, what: str) -> Dict[str, Any]:
        """Ответ модели словарём; сеть, срок и ответ не по схеме - отказ с причиной, а не «надписей нет»."""
        started = self._clock()
        try:
            answer = self._describe(jpeg, prompt(what), SCHEMA)
        except Exception as error:  # noqa: BLE001 - сеть или модель упали: причина в журнал, человеку - отказ
            self._log(f"чтение: модель не ответила: {type(error).__name__}: {str(error)[:200]}")
            return {"ok": False, "reason": REASON_MODEL_FAILED}
        texts = parse_texts(answer)
        if texts is None:
            self._log("чтение: ответ модели не по схеме")
            return {"ok": False, "reason": REASON_BAD_ANSWER}
        self._log(f"чтение: надписей {len(texts)}, модель думала {self._clock() - started:.0f} с")
        return {"ok": True, "reason": "", "texts": texts}

    @staticmethod
    def _keep(result: Dict[str, Any], archive: Optional[Archive], jpeg: bytes) -> None:
        """Кадр и итог - в архив наблюдений: по ним видно, робот не дочитал или камера не разглядела."""
        if archive is None:
            return
        result["id"] = archive.dir.name
        result["frame"] = archive.save("frame.jpg", jpeg)
        archive.close(result)
