"""local_read.py - прочесть надписи кадра на самом роботе, без облака (#7610, п. 4) - без ROS.

Две сети PP-OCRv5 (Apache-2.0): первая находит строки, вторая - восточнославянская - читает их по-русски; обе считает
процессор, одним ядром: секунда-полторы на кадр и по 0,1-0,3 с на строку. Здесь - всё вокруг сетей:

* :func:`lines_at` - строки по карте вероятностей: наклонная рамка и уверенность;
* :func:`cut` - строка, выпрямленная и повёрнутая горизонтально; буквы из неё - :mod:`local_letters`;
* :func:`signs_of` - соседние строки одной таблички - одна надпись;
* :class:`LocalReader` - кадр → надписи ``{"text", "place", "box"}``, как у облачного чтения (:mod:`read_text`);
* :class:`OnDemand` - читалка из файлов Ресурсного пака; открывает их, когда понадобилась.

Экзамен - docs/research/2027-01-01-signs-without-internet.md.
"""

from __future__ import annotations

import math
import threading
import time
from pathlib import Path
from typing import Any, Callable, Dict, List, NamedTuple, Optional, Sequence, Tuple, Union

import numpy as np

from .local_letters import Letters, Speller, WordList, scripts_of, tidy

#: Папка моделей на хосте; имена - как в ``resource_pack/manifest.yaml``.
MODELS = "/opt/rob_box/models/pp-ocrv5"
FIND_MODEL, READ_MODEL, WORDS_FILE = "find.onnx", "read_eslav.onnx", "russian.txt"
#: Сеть «где строки» ждёт стороны, кратные этому; короткую сторону кадра доводим до :data:`FIND_SIDE`.
FIND_STEP = 32
FIND_SIDE = 736
#: Точка карты - буква, если вероятность выше; строка годится, если в среднем по ней - выше второго числа.
FIND_POINT = 0.3
FIND_LINE = 0.5
#: Сеть обводит строку уже, чем она есть: раздвигаем рамку на долю площади к периметру.
FIND_WIDEN = 1.6
#: Строки ниже этого, точек, робот читает наугад - не читаем; больше стольких на кадре - берём самые крупные.
LINE_MIN_PX = 12.0
LINES_MAX = 24
#: Высота строки для читающей сети, наименьшая и наибольшая ширина.
READ_HEIGHT = 48
READ_MIN_WIDTH = 320
READ_MAX_WIDTH = 2400
#: Строка, которая настолько выше своей ширины, написана сверху вниз - поворачиваем.
UPRIGHT = 1.5
#: Строке верим, если уверены в такой доле её букв.
SURE_LINE = 0.7
#: Строки - одна надпись: просвет между ними - не больше высоты меньшей во столько раз, буквы крупнее не больше чем во
#: столько, наклон общий. Одна под другой: под номером кабинета - мелкая подпись; рядом в строке: «ЭТАЖ   1».
UNDER_GAP, UNDER_TALLER = 0.9, 6.0
BESIDE_GAP, BESIDE_TALLER = 1.5, 2.0
SIGN_TURN_DEG = 10.0

#: Какую долю высоты рамки занимает сама буква.
LETTER_SHARE = 0.5

#: Сеть: вход → ответ.
Net = Callable[[np.ndarray], np.ndarray]


class Line(NamedTuple):
    """Строка на кадре, в точках: середина, стороны и наклон рамки; ``text`` - после чтения."""

    centre: Tuple[float, float]
    width: float
    height: float
    angle: float
    text: str = ""


def for_finding(rgb: np.ndarray) -> np.ndarray:
    """Кадр → вход сети «где строки»."""
    import cv2  # noqa: PLC0415 - тяжёлая зависимость, есть в образе узла

    height, width = rgb.shape[:2]
    scale = max(1.0, FIND_SIDE / min(height, width))
    size = [max(FIND_STEP, round(side * scale / FIND_STEP) * FIND_STEP) for side in (width, height)]
    return _as_input(cv2.resize(rgb, size))


def _as_input(picture: np.ndarray) -> np.ndarray:
    """Картинка RGB → вход сети: каналы BGR, от -1 до 1."""
    return ((picture[:, :, ::-1].astype(np.float32) / 255.0 - 0.5) / 0.5).transpose(2, 0, 1)[None]


def lines_at(heat: np.ndarray, width: int, height: int) -> List[Line]:
    """Карта вероятностей → строки в точках кадра ``width`` × ``height``, крупные первыми."""
    import cv2  # noqa: PLC0415 - тяжёлая зависимость, есть в образе узла

    heat = heat.reshape(heat.shape[-2:])
    across, down = width / heat.shape[1], height / heat.shape[0]
    outlines, _tree = cv2.findContours((heat > FIND_POINT).astype(np.uint8), cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    found = []
    for outline in outlines:
        centre, sides, angle = rect = cv2.minAreaRect(outline)
        if min(sides) < 3 or _inside(heat, cv2.boxPoints(rect)) < FIND_LINE:
            continue
        grow = sides[0] * sides[1] * FIND_WIDEN / (sides[0] + sides[1])
        corners = cv2.boxPoints((centre, (sides[0] + grow, sides[1] + grow), angle)) * (across, down)
        found.append(_line(corners))
    return sorted((line for line in found if line.height >= LINE_MIN_PX), key=lambda line: -line.height)[:LINES_MAX]


def _inside(heat: np.ndarray, corners: np.ndarray) -> float:
    """Средняя вероятность внутри рамки."""
    import cv2  # noqa: PLC0415 - тяжёлая зависимость, есть в образе узла

    left, top = np.maximum(np.floor(corners.min(axis=0)).astype(int), 0)
    right, bottom = np.ceil(corners.max(axis=0)).astype(int) + 1
    part = heat[top:bottom, left:right]
    if part.size == 0:
        return 0.0
    mask = np.zeros(part.shape, dtype=np.uint8)
    cv2.fillPoly(mask, [(corners - (left, top)).astype(np.int32)], 1)
    return float(cv2.mean(part, mask)[0])


def _line(corners: np.ndarray) -> Line:
    """Рамка по четырём углам: ширина - вдоль строки, наклон - от -45° до 45°; написано сверху вниз - ±90°."""
    by_side = corners[np.argsort(corners[:, 0])]
    top_left, bottom_left = by_side[:2][np.argsort(by_side[:2, 1])]
    top_right, bottom_right = by_side[2:][np.argsort(by_side[2:, 1])]
    along = (top_right + bottom_right - top_left - bottom_left) / 2.0
    down = (bottom_left + bottom_right - top_left - top_right) / 2.0
    centre = corners.mean(axis=0)
    return Line(
        centre=(float(centre[0]), float(centre[1])),
        width=float(np.hypot(*along)),
        height=float(np.hypot(*down)),
        angle=math.degrees(math.atan2(along[1], along[0])),
    )


def corners_of(line: Line) -> np.ndarray:
    """Углы рамки: сверху слева, сверху справа, снизу справа, снизу слева."""
    turn = math.radians(line.angle)
    along = np.array([math.cos(turn), math.sin(turn)]) * line.width / 2.0
    down = np.array([-math.sin(turn), math.cos(turn)]) * line.height / 2.0
    centre = np.array(line.centre)
    return np.stack([centre - along - down, centre + along - down, centre + along + down, centre - along + down])


def cut(rgb: np.ndarray, line: Line) -> np.ndarray:
    """Строка из кадра, выпрямленная; написанная сверху вниз - повёрнута."""
    import cv2  # noqa: PLC0415 - тяжёлая зависимость, есть в образе узла

    width, height = max(1, round(line.width)), max(1, round(line.height))
    flat = np.array([[0, 0], [width, 0], [width, height], [0, height]], dtype=np.float32)
    turn = cv2.getPerspectiveTransform(corners_of(line).astype(np.float32), flat)
    picture = cv2.warpPerspective(rgb, turn, (width, height), flags=cv2.INTER_CUBIC, borderMode=cv2.BORDER_REPLICATE)
    return np.ascontiguousarray(np.rot90(picture)) if height >= UPRIGHT * width else picture


def for_reading(picture: np.ndarray) -> np.ndarray:
    """Строка → вход читающей сети: высота одна на всех, справа до наименьшей ширины - серое поле."""
    import cv2  # noqa: PLC0415 - тяжёлая зависимость, есть в образе узла

    height, width = picture.shape[:2]
    wide = min(READ_MAX_WIDTH, max(1, math.ceil(READ_HEIGHT * width / height)))
    blob = np.zeros((1, 3, READ_HEIGHT, max(READ_MIN_WIDTH, wide)), dtype=np.float32)
    blob[:, :, :, :wide] = _as_input(cv2.resize(picture, (wide, READ_HEIGHT)))
    return blob


def signs_of(lines: Sequence[Line], width: int, height: int) -> List[Dict[str, Any]]:
    """Строки → надписи ``{"text", "place", "box"}``: строки одной таблички - вместе, крупные надписи первыми.
    ``letter`` - высота самой крупной буквы в долях кадра."""
    ours, theirs = (sum(counts) for counts in zip((0, 0), *(scripts_of(line.text) for line in lines)))
    groups: List[List[Line]] = []
    for line in lines:
        mine = [group for group in groups if any(_one_sign(line, other) for other in group)]
        groups = [group for group in groups if group not in mine] + [
            [line, *(other for group in mine for other in group)]
        ]
    groups.sort(key=lambda group: -max(line.height for line in group))
    return [
        {
            "text": " ".join(tidy(line.text, ours >= theirs) for line in _in_order(group)),
            "place": "",
            "box": _box(group, width, height),
            "letter": round(max(line.height for line in group) * LETTER_SHARE / height, 4),
        }
        for group in groups
    ]


def _from(line: Line, point: Tuple[float, float], angle: float) -> Tuple[float, float]:
    """Где точка от середины строки, если смотреть под углом ``angle``: вдоль и поперёк."""
    turn = math.radians(angle)
    x, y = point[0] - line.centre[0], point[1] - line.centre[1]
    return x * math.cos(turn) + y * math.sin(turn), y * math.cos(turn) - x * math.sin(turn)


def _one_sign(one: Line, other: Line) -> bool:
    """Строки одной таблички: одна под другой или рядом в ряду, наклон общий."""
    if abs(one.angle - other.angle) > SIGN_TURN_DEG:
        return False
    low, high = sorted((one.height, other.height))
    along, down = map(abs, _from(one, other.centre, (one.angle + other.angle) / 2.0))
    along -= (one.width + other.width) / 2.0
    down -= (one.height + other.height) / 2.0
    under = along < 0.0 and down < UNDER_GAP * low and high < UNDER_TALLER * low
    beside = down < -0.5 * low and along < BESIDE_GAP * low and high < BESIDE_TALLER * low
    return under or beside


def _in_order(group: Sequence[Line]) -> List[Line]:
    """Как читают: сверху вниз, в ряду - слева направо."""
    angle = sum(line.angle for line in group) / len(group)
    placed = sorted(((*_from(group[0], line.centre, angle), line) for line in group), key=lambda one: one[1])
    rows: List[List[Tuple[float, float, Line]]] = []
    for along, down, line in placed:
        if rows and down - rows[-1][0][1] < 0.5 * min(line.height, rows[-1][0][2].height):
            rows[-1].append((along, down, line))
        else:
            rows.append([(along, down, line)])
    return [line for row in rows for _along, _down, line in sorted(row, key=lambda one: one[0])]


def _box(group: Sequence[Line], width: int, height: int) -> List[float]:
    """Рамка надписи в долях кадра: ``[x0, y0, x1, y1]``."""
    corners = np.concatenate([corners_of(line) for line in group]) / (width, height)
    return [round(float(side), 4) for side in np.clip([*corners.min(axis=0), *corners.max(axis=0)], 0.0, 1.0)]


class LocalReader:
    """Надписи кадра без облака."""

    def __init__(self, find: Net, read: Net, speller: Speller) -> None:
        self._find = find
        self._read = read
        self._speller = speller

    def __call__(self, rgb: np.ndarray) -> List[Dict[str, Any]]:
        """Кадр RGB → надписи; строки, в которых уверенных букв мало, выброшены."""
        height, width = rgb.shape[:2]
        lines = []
        for line in lines_at(self._find(for_finding(rgb)), width, height):
            text, sure = self._speller.spell(self._read(for_reading(cut(rgb, line))))
            if text and sure >= SURE_LINE:
                lines.append(line._replace(text=text))
        return signs_of(lines, width, height)


class OnDemand:
    """Читалка, которая открывает модели при первом чтении: 3-4 с и 300 МБ нужны, только когда облако молчит."""

    def __init__(self, folder: Union[str, Path] = MODELS, log: Callable[[str], None] = print) -> None:
        self._folder = Path(folder)
        self._log = log
        self._lock = threading.Lock()
        self._reader: Optional[LocalReader] = None
        missing = [name for name in (FIND_MODEL, READ_MODEL) if not (self._folder / name).is_file()]
        #: Есть ли чем читать и слово об этом для журнала.
        self.ready = not missing
        self.about = (
            "без облака - сам" if self.ready else f"без облака - никак: нет {', '.join(missing)} в {self._folder}"
        )

    def __call__(self, rgb: np.ndarray) -> Optional[List[Dict[str, Any]]]:
        """Кадр RGB → надписи; читать нечем - ``None``."""
        if not self.ready:
            return None
        with self._lock:
            if self._reader is None:
                started = time.monotonic()
                self._reader = reader_from(self._folder)
                self._log(f"чтение: открыл свою читалку за {time.monotonic() - started:.1f} с")
        return self._reader(rgb)


def reader_from(folder: Union[str, Path] = MODELS, threads: int = 1) -> LocalReader:
    """Читалка из файлов ``folder``. Словаря нет - читает и без него, неразобранных букв больше."""
    import onnxruntime  # noqa: PLC0415 - есть только в образе зрения

    folder = Path(folder)
    options = onnxruntime.SessionOptions()
    options.intra_op_num_threads = threads
    options.inter_op_num_threads = 1
    options.enable_cpu_mem_arena = options.enable_mem_pattern = False  # пик 290 МБ вместо 490, время то же

    def net(name: str) -> Tuple[Net, Any]:
        session = onnxruntime.InferenceSession(str(folder / name), options, providers=["CPUExecutionProvider"])
        wanted = session.get_inputs()[0].name
        return (lambda blob: session.run(None, {wanted: blob})[0]), session

    find, _session = net(FIND_MODEL)
    read, session = net(READ_MODEL)
    signs = session.get_modelmeta().custom_metadata_map["character"].splitlines()
    listed = folder / WORDS_FILE
    words = WordList.from_file(listed) if listed.is_file() else ()
    return LocalReader(find, read, Speller(Letters(signs), words))


__all__ = [
    "Line",
    "LocalReader",
    "OnDemand",
    "corners_of",
    "cut",
    "for_finding",
    "for_reading",
    "lines_at",
    "reader_from",
    "signs_of",
]
