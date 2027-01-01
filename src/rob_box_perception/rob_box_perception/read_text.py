"""read_text.py - «что тут написано?» (#7302): резкие кадры, вопрос визуальной модели, разбор ответа - без ROS.

Владелец 26.12.2026 (Telegram, 20:21Z) на «робот читает таблички»: «да, это должно быть как-то в контексте ну или в
карте где такое было написано». Кадр - передняя камера, 1280×720; облако - то же, что у «понаблюдай» и кличек
(``vision_llm``), а модель своя, без рассуждения: на кадрах этажа, где надписей много, рассуждающая не отвечала вовсе.
Проба 27.12 на них и на рисованных табличках: читает буквы от 8 пикселей (3 см с двух метров - 14), рамки точные до 1 %
кадра, на кадре без надписей отвечает пустым списком; два чтения разом - 3-9 с, 0,4 цента.

* :func:`enlarged` - из кадров за :data:`FRAMES_WINDOW_S` берём самые резкие (робот или лист в руках могли дрогнуть) и
  увеличиваем: модель режет картинку на клетки, и мелкой букве их достаётся больше;
* :func:`prompt`, :data:`SCHEMA`, :func:`parse_texts` - вопрос модели и разбор ответа;
* :mod:`read_agree` - читаем :data:`READINGS` раза и отвечаем тем, на чём чтения сошлись;
* :func:`spot_of` - где надпись от камеры: по рамке и глубине; по ней слой карты ставит её на карту;
* :class:`TextReader` - одно чтение: кадр, модель, итог словарём для темы результата. Облако не прочло - нет сети,
  потолок вызовов, приватность - читает сам (:mod:`local_read`): буквы от 12 пикселей вместо восьми, зато без интернета.
"""

from __future__ import annotations

import json
import math
import time
from concurrent.futures import ThreadPoolExecutor
from typing import Any, Callable, Dict, List, NamedTuple, Optional, Sequence, Tuple

from .observation_frames import RigidTransform
from .observation_geometry import STATUS_NO_DEPTH_STREAM, estimate_position
from .observe import encode_crop
from .observe_runner import (
    REASON_BUDGET,
    REASON_CAMERA_SILENT,
    REASON_NO_MODEL,
    Archive,
    Describe,
)
from .read_agree import agreed

#: Темы чтения (``std_msgs/String``, JSON): запрос ``{"request_id", "what"}`` и итог. Издатель итога - ``observe_node``,
#: читают тул ``read_text`` и слой карты.
REQUEST_TOPIC = "/perception/read/request"
RESULT_TOPIC = "/perception/read/result"

#: Сколько собираем кадры, с: камера даёт 5 кадров в секунду, смазанный один из пяти-шести роли не играет.
FRAMES_WINDOW_S = 1.0
FRAMES_POLL_S = 0.05
#: Кадр уходит модели целиком и увеличенным вдвое: так она прочла стикеры, которые на обычном придумывала.
FRAME_ZOOM = 2
#: Сколько раз читаем - разом, по своему кадру.
READINGS = 2
#: Надписей в ответе и знаков в одной - не больше: витрина или газета вслух всё равно не читается.
TEXTS_MAX = 20
TEXT_MAX_CHARS = 300
PLACE_MAX_CHARS = 60
WHAT_MAX_CHARS = 120
#: Рамка в ответе модели - в тысячных долях ширины и высоты кадра.
BOX_SCALE = 1000
#: Рамка ближе этого к краю кадра - надпись видна не вся, доли кадра: у обрезанной модель ставит 0,993-1.
FRAME_EDGE = 0.01

#: Наклон таблички мерим по полосе шире рамки во столько раз: стена вокруг таблички - в той же плоскости.
PLANE_WIDEN = 1.4
#: Уже этого, м, и реже стольких точек наклон не меряем: шум глубины больше самого наклона.
PLANE_MIN_WIDTH_M = 0.12
PLANE_MIN_POINTS = 200
#: Точки дальше этого от плоскости, м, - уже не табличка: край двери, рука, пустота за коробкой.
PLANE_BAND_M = 0.06
#: Круче не верим: такую табличку камера не прочла бы.
PLANE_MAX_SLOPE = 2.0
_UNIT = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))

#: Своя читалка: кадр RGB → надписи ``{"text", "place", "box"}``; прочесть нечем - ``None``.
OwnReader = Callable[[Any], Optional[List[Dict[str, Any]]]]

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


class View(NamedTuple):
    """Кадр камеры и глубина к нему: поля ``gaze.Frame``, которые нужны чтению."""

    rgb: Any
    stamp: float
    frame_id: str = ""
    #: Глубина, мм, и ``(fx, fy, cx, cy)``; нет - причина в ``depth_status``.
    depth_mm: Any = None
    intrinsics: Optional[Sequence[float]] = None
    depth_status: str = STATUS_NO_DEPTH_STREAM


#: Камера на роботе: точка кадра камеры → ``base_link``. Нужен от неё только наклон.
Camera = RigidTransform
#: Строки поворота «кадр камеры → вперёд, вправо, вверх» по горизонту.
Level = Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]


def level_of(camera: Camera) -> Level:
    """Оси камеры, выровненные по полу: вперёд - куда она смотрит, вправо и вверх. Камера робота задрана на 15°, и без
    этого табличка на двух метрах вставала бы на 17 см дальше."""
    origin = camera.apply((0.0, 0.0, 0.0))
    axes = [[there - here for there, here in zip(camera.apply(axis), origin)] for axis in _UNIT]
    heading = math.atan2(axes[2][1], axes[2][0])
    ahead, right = (math.cos(heading), math.sin(heading)), (math.sin(heading), -math.cos(heading))
    return (
        tuple(axis[0] * ahead[0] + axis[1] * ahead[1] for axis in axes),
        tuple(axis[0] * right[0] + axis[1] * right[1] for axis in axes),
        tuple(axis[2] for axis in axes),
    )


def cut_off(box: Optional[Sequence[float]]) -> bool:
    """Ушла ли надпись за край кадра. На стенде из «УЧЕБНЫЙ КОРПУС» так вышло «БОКС Й КОРПУС»."""
    return box is not None and (min(box) <= FRAME_EDGE or max(box) >= 1.0 - FRAME_EDGE)


def spot_of(view: View, box: Optional[Sequence[float]], camera: Optional[Camera]) -> Dict[str, Any]:
    """Где надпись от камеры по полу, м: ``ahead_m`` вперёд, ``right_m`` вправо, ``up_m`` вверх, ``width_m`` ширина;
    ``slope`` - на сколько метров табличка уходит вдаль на метр вправо, ``None`` - наклон не измерить. Места нет -
    ``trouble`` с причиной."""
    if box is None:
        return {"trouble": "нет рамки"}
    if cut_off(box):  # середины у неё не видно, и слово - не то, что написано
        return {"trouble": "видна не вся"}
    if camera is None:
        return {"trouble": "как стоит камера, неизвестно"}
    height, width = view.rgb.shape[:2]
    left, top, right, bottom = box[0] * width, box[1] * height, box[2] * width, box[3] * height
    bbox = ((left + right) / 2.0, (top + bottom) / 2.0, right - left, bottom - top)
    found = estimate_position(view.depth_mm, view.intrinsics, bbox, upstream_status=view.depth_status)
    if not found.valid:
        return {"trouble": found.status}
    level = level_of(camera)
    ahead_m, right_m, up_m = (sum(turn * part for turn, part in zip(row, found.position)) for row in level)
    width_m = (right - left) * found.position[2] / float(view.intrinsics[0])
    slope = _slope(view, bbox, found.position[2], level) if width_m >= PLANE_MIN_WIDTH_M else None
    return {
        "ahead_m": round(ahead_m, 3),
        "right_m": round(right_m, 3),
        "up_m": round(up_m, 3),
        "width_m": round(width_m, 3),
        "slope": None if slope is None else round(slope, 3),
    }


def _slope(view: View, bbox: Sequence[float], depth_m: float, level: Level) -> Optional[float]:
    """Наклон плоскости таблички по глубине вокруг неё; мало точек или слишком круто - ``None``."""
    import numpy as np  # noqa: PLC0415 - как в observation_geometry: модуль живёт и без numpy

    fx, fy, cx, cy = (float(value) for value in view.intrinsics)
    height, width = view.depth_mm.shape[:2]
    half_w, half_h = bbox[2] * PLANE_WIDEN / 2.0, bbox[3] * PLANE_WIDEN / 2.0
    left, right = max(0, int(bbox[0] - half_w)), min(width, int(bbox[0] + half_w) + 1)
    top, bottom = max(0, int(bbox[1] - half_h)), min(height, int(bbox[1] + half_h) + 1)
    depth = np.asarray(view.depth_mm[top:bottom, left:right], dtype=np.float64) / 1000.0
    rows, columns = np.mgrid[top:bottom, left:right].astype(np.float64)
    # Полоса вокруг середины таблички: при наклоне PLANE_MAX_SLOPE её края отстоят не дальше.
    near = np.abs(depth - depth_m) <= PLANE_BAND_M + PLANE_MAX_SLOPE * half_w * depth_m / fx
    depth = depth[near]
    seen = np.stack([(columns[near] - cx) * depth / fx, (rows[near] - cy) * depth / fy, depth])
    ahead, across = np.asarray(level[0]) @ seen, np.asarray(level[1]) @ seen
    for _ in range(3):  # край двери и рука тянут прямую на себя: отбросили далёкие точки - провели заново
        if ahead.size < PLANE_MIN_POINTS or float(np.ptp(across)) < PLANE_MIN_WIDTH_M:
            return None
        slope, start = np.polyfit(across, ahead, 1)
        close = np.abs(ahead - (slope * across + start)) <= PLANE_BAND_M
        if bool(close.all()):
            break
        ahead, across = ahead[close], across[close]
    return float(slope) if abs(slope) <= PLANE_MAX_SLOPE else None


def sharpness(rgb: Any) -> float:
    """Резкость кадра: дисперсия лапласиана яркости. Смаз её роняет."""
    import cv2  # noqa: PLC0415 - тяжёлая зависимость, есть в образе узла

    return float(cv2.Laplacian(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY), cv2.CV_64F).var())


def enlarged(rgb: Any) -> Optional[bytes]:
    """JPEG кадра, увеличенного в :data:`FRAME_ZOOM`."""
    import cv2  # noqa: PLC0415 - тяжёлая зависимость, есть в образе узла

    height, width = rgb.shape[:2]
    size = (width * FRAME_ZOOM, height * FRAME_ZOOM)
    return encode_crop(cv2.resize(rgb, size, interpolation=cv2.INTER_CUBIC), None, max_side=max(size))


def collect_views(
    view: Callable[[], Optional[View]], clock: Callable[[], float], sleep: Callable[[float], None]
) -> List[View]:
    """Разные кадры за окно; камера молчит - пусто. Глубина догоняет кадр: берём последнее, что о нём знаем."""
    views: List[View] = []
    deadline = clock() + FRAMES_WINDOW_S
    while True:
        latest = view()
        if latest is not None and views and latest.stamp == views[-1].stamp:
            views[-1] = latest
        elif latest is not None:
            views.append(latest)
        if clock() >= deadline:
            return views
        sleep(FRAMES_POLL_S)


class TextReader:
    """Ответ на «что тут написано?»: собрать кадры, выбрать резкие, прочесть их, сверить чтения, вернуть итог."""

    def __init__(
        self,
        view: Callable[[], Optional[View]],
        describe: Optional[Describe],
        budget: Any,
        camera: Callable[[str], Optional[Camera]] = lambda frame_id: None,
        own: Optional[OwnReader] = None,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
        wall: Callable[[], float] = time.time,
        log: Callable[[str], None] = print,
    ) -> None:
        self._view = view
        self._describe = describe
        self._budget = budget
        self._camera = camera
        self._own = own
        self._clock = clock
        self._sleep = sleep
        self._wall = wall
        self._log = log

    def run(self, request: Dict[str, Any], archive: Optional[Archive]) -> Dict[str, Any]:
        """Прочитать по запросу ``{what}``; итог - словарь для темы результата: ``texts`` либо ``reason``."""
        if self._describe is None and self._own is None:
            return {"ok": False, "reason": REASON_NO_MODEL}
        views = collect_views(self._view, self._clock, self._sleep)
        if not views:
            return {"ok": False, "reason": REASON_CAMERA_SILENT}
        sharp = sorted(views, key=lambda view: sharpness(view.rgb), reverse=True)
        chosen = sharp[0]
        frames = [enlarged(view.rgb) for view in (sharp * READINGS)[:READINGS]]
        if None in frames:
            return {"ok": False, "reason": REASON_NO_FRAME}
        result = self._by_cloud(frames, str(request.get("what") or ""))
        if not result["ok"]:
            result = self._by_itself(sharp[:READINGS], result)
        result.update(stamp=chosen.stamp, frames=len(views))
        camera = self._camera(chosen.frame_id) if result.get("texts") else None
        for row in result.get("texts", ()):
            row["spot"] = spot_of(chosen, row["box"], camera)
            if cut_off(row["box"]):  # человеку скажем «видна не вся»: слова с неё обрезаны
                row["place"] = ", ".join(filter(None, (row["place"], "видна не вся")))
        self._keep(result, archive, frames[0])
        return result

    def _by_cloud(self, frames: Sequence[bytes], what: str) -> Dict[str, Any]:
        """Чтение облачной моделью; её нет или потолок вызовов выбран - отказ с причиной."""
        if self._describe is None:
            return {"ok": False, "reason": REASON_NO_MODEL}
        paid = [frame for frame in frames if self._budget.try_acquire(self._wall())]
        return self._ask(paid, what) if paid else {"ok": False, "reason": REASON_BUDGET}

    def _by_itself(self, views: Sequence[View], refusal: Dict[str, Any]) -> Dict[str, Any]:
        """Чтение своей читалкой, тоже дважды; её нет или она упала - прежний отказ ``refusal``."""
        if self._own is None:
            return refusal
        started = self._clock()
        try:
            with ThreadPoolExecutor(max_workers=len(views)) as pool:
                readings = list(pool.map(lambda view: self._own(view.rgb), views))
        except Exception as error:  # noqa: BLE001 - чужая библиотека: причина в журнал, человеку - отказ облака
            self._log(f"чтение: своя читалка упала: {type(error).__name__}: {str(error)[:200]}")
            return refusal
        if None in readings:
            return refusal
        texts = agreed(*readings) if len(readings) == READINGS else readings[0]
        counts = f"надписей {[len(one) for one in readings]}, сошлось {len(texts)}"
        self._log(f"чтение: облако - {refusal['reason']}, прочёл сам: {counts}, {self._clock() - started:.0f} с")
        return {"ok": True, "reason": "", "texts": texts, "own": True}

    def _ask(self, frames: Sequence[bytes], what: str) -> Dict[str, Any]:
        """Прочесть кадры разом и свести чтения; не вышло ни одно - отказ с причиной, а не «надписей нет»."""
        started = self._clock()
        with ThreadPoolExecutor(max_workers=len(frames)) as pool:
            answers = list(pool.map(lambda jpeg: self._read(jpeg, what), frames))
        readings = [texts for texts, _reason in answers if texts is not None]
        if not readings:
            return {"ok": False, "reason": answers[0][1]}
        checked = len(readings) == READINGS
        texts = agreed(*readings) if checked else readings[0]
        note = f"сошлось {len(texts)}" if checked else "сверить не с чем"
        self._log(f"чтение: надписей {[len(one) for one in readings]}, {note}, {self._clock() - started:.0f} с")
        return {"ok": True, "reason": "", "texts": texts}

    def _read(self, jpeg: bytes, what: str) -> Tuple[Optional[List[Dict[str, Any]]], str]:
        """Одно чтение: надписи - или ``None`` и причина: сеть, срок, ответ не по схеме."""
        try:
            answer = self._describe(jpeg, prompt(what), SCHEMA)
        except Exception as error:  # noqa: BLE001 - сеть или модель упали: причина в журнал, человеку - отказ
            self._log(f"чтение: модель не ответила: {type(error).__name__}: {str(error)[:200]}")
            return None, REASON_MODEL_FAILED
        texts = parse_texts(answer)
        if texts is None:
            self._log("чтение: ответ модели не по схеме")
            return None, REASON_BAD_ANSWER
        return texts, ""

    @staticmethod
    def _keep(result: Dict[str, Any], archive: Optional[Archive], jpeg: bytes) -> None:
        """Кадр и итог - в архив наблюдений: по ним видно, робот не дочитал или камера не разглядела."""
        if archive is None:
            return
        result["id"] = archive.dir.name
        result["frame"] = archive.save("frame.jpg", jpeg)
        archive.close(result)
