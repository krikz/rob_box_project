"""Описание и кличка Предмета карты: снимок с камеры — облачной модели, её ответ — слою (ADR-0169 §3, #4369).

Кому нужно описание, решает слой на Main: номера таких Предметов — в ``wanted`` темы ``/map_layer/items``. Узел
детектора на Vision Pi отдаёт сюда каждый свой кадр. ``ItemPortraits`` ждёт кадра, где нужный Предмет виден крупно,
целиком и без людей рядом, показывает вырезку модели и публикует её ответ в ``/map_layer/portraits``. Годится ли
кличка, снова решает слой. Узнала модель предмет — вместе с ответом едет и снимок поменьше: слой хранит его, чтобы
показать предмет человеку.

Снимки уходят в облако только в режиме ``workshop`` (``FACE_PRIVACY_MODE``). Человека на вырезке видит сам детектор,
лицо — детектор лиц: снимок ждёт, пока тот разберёт свои кадры (``PortraitParams.face_slack_sec``).
"""

from __future__ import annotations

import math
import queue
import threading
import time
from dataclasses import replace
from typing import Any, Callable, Dict, FrozenSet, Iterable, List, Mapping, NamedTuple, Optional, Sequence, Tuple

from rob_box_core import persona

from rob_box_nav_common import map_layer_status
from rob_box_nav_common.map_item_words import item_word
from rob_box_perception import camera_frame, observe, vision_llm
from rob_box_perception.map_layer import portraits
from rob_box_perception.map_layer.model import GONE, MapFrame, MapItem, Pose, item_from
from rob_box_perception.map_layer.params import MapLayerParams, PortraitParams, ViewParams
from rob_box_perception.map_layer.visibility import is_cut_off, is_turning

OBSERVATIONS_TOPIC = "/perception/observations"
ENV_PRIVACY_MODE = "FACE_PRIVACY_MODE"
#: Единственный режим, в котором снимки можно показывать облаку.
WORKSHOP = "workshop"
ENV_MAX_PER_HOUR = "MAP_LAYER_VLM_MAX_PER_HOUR"
DEFAULT_MAX_PER_HOUR = 10

#: Снимок для слоя: столько пикселей по длинной стороне. Тяжелее предела — берём следующий размер.
_PHOTO_SIDES = (480, 360, 240)
_PHOTO_MAX_BYTES = 50_000
#: Столько наблюдений ждут в очереди: это секунд десять, а нужны последние две.
_OBSERVATIONS_DEPTH = 200
_PEOPLE = (observe.KIND_PERSON, observe.KIND_FACE)

_Sides = Tuple[float, float, float, float]


class _Shot(NamedTuple):
    """Снимок Предмета, который ждёт ответа детектора лиц."""

    item: MapItem
    stamp: float
    source: str
    rgb: Any
    rect: observe.Rect
    taken_at: float


def _in_background(job: Callable[[], None]) -> None:
    threading.Thread(target=job, name="item-portrait", daemon=True).start()


class ItemPortraits:
    """Рассматривает нужные слою Предметы, по одному вопросу за раз.

    ``describe`` — вызов модели (``vision_llm``), ``observations`` — что пришло в ``/perception/observations`` с
    прошлого раза, ``start`` запускает вызов модели вне потока узла.
    """

    def __init__(
        self,
        describe: Callable[[bytes, str, Dict[str, Any]], str],
        budget: persona.CallBudget,
        observations: Callable[[], Iterable[Any]],
        publish: Callable[[str], None],
        log: Callable[[str], None],
        clock: Callable[[], float] = time.monotonic,
        start: Callable[[Callable[[], None]], None] = _in_background,
    ) -> None:
        self._describe = describe
        self._budget = budget
        self._observations = observations
        self._publish = publish
        self._log = log
        self._clock = clock
        self._start = start
        self._params = PortraitParams()
        self._layer = MapLayerParams()
        self._view = ViewParams()
        self._items: Tuple[MapItem, ...] = ()
        self._wanted: FrozenSet[str] = frozenset()
        self._last_frame: Optional[MapFrame] = None
        self._shot: Optional[_Shot] = None
        self._asking = False
        self._answers: "queue.SimpleQueue[portraits.Answer]" = queue.SimpleQueue()
        #: Когда спросили о Предмете: слой берёт ответ не сразу и всё это время числит Предмет нужным.
        self._asked: Dict[str, float] = {}
        #: Клички, которые модель уже предлагала: слой мог их не взять, и второй раз они не нужны.
        self._offered: List[str] = []
        self._out_of_budget = False

    def on_items(self, text: str) -> None:
        """Слой карты рассказал, какие Предметы на ней есть и о каких спросить."""
        layer = map_layer_status.parse(text)
        if layer is None:
            return
        try:
            self._items = tuple(map(item_from, layer["items"]))
        except (AttributeError, KeyError, TypeError) as error:
            self._log(f"[предметы] слой карты пишет не так, как я читаю ({error!r}): описаний не будет")
            self._items = ()
        self._wanted = frozenset(layer.get("wanted", ()))

    def look(
        self,
        frame: Any,
        observations: Sequence[Mapping[str, Any]],
        raw_events: Iterable[Mapping[str, Any]],
        camera: Optional[Tuple[float, float, float]],
    ) -> None:
        """Очередной кадр детектора (``gaze.Frame``), снятый из ``camera`` на карте.

        ``observations`` — опубликованные наблюдения, ``raw_events`` — всё, что нашёл детектор, и неуверенное тоже.
        """
        self._deliver()
        sharp = self._is_sharp(frame.stamp, camera)
        if self._asking:
            return
        if self._shot is not None:
            self._check_faces(self._shot)
        elif sharp and self._wanted and self._has_budget():
            self._shot = self._choose(frame, observations, raw_events)

    def _deliver(self) -> None:
        """Модель ответила — передать слою."""
        try:
            answer = self._answers.get_nowait()
        except queue.Empty:
            return
        self._asking = False
        if answer.nickname:
            self._offered.append(answer.nickname)
        self._publish(portraits.payload(answer))

    def _is_sharp(self, stamp: float, camera: Optional[Tuple[float, float, float]]) -> bool:
        before = self._last_frame
        self._last_frame = None if camera is None else MapFrame(stamp, Pose(*camera))
        return self._last_frame is not None and not is_turning(before, self._last_frame, self._view)

    def _has_budget(self) -> bool:
        spent = not self._budget.remaining(self._clock())
        if spent and not self._out_of_budget:
            self._log(f"[предметы] потолок {self._budget.per_window} вызовов модели в час выбран: остальные позже")
        self._out_of_budget = spent
        return not spent

    def _choose(
        self, frame: Any, observations: Sequence[Mapping[str, Any]], raw_events: Iterable[Mapping[str, Any]]
    ) -> Optional[_Shot]:
        """Снимок самого крупного из нужных Предметов на кадре."""
        people = [
            _sides(
                event["bbox_cx"] * frame.original_w,
                event["bbox_cy"] * frame.original_h,
                event["bbox_w"] * frame.original_w,
                event["bbox_h"] * frame.original_h,
            )
            for event in raw_events
            if event["class_name"] in _PEOPLE
        ]
        shots = []
        for seen in observations:
            item = self._wanted_item(seen)
            rect = self._crop(seen, frame) if item is not None else None
            if rect is not None and not any(_overlap(rect, person) for person in people):
                shots.append(_Shot(item, frame.stamp, frame.source_name, frame.rgb, rect, self._clock()))
        return max(shots, key=lambda shot: _area(shot.rect), default=None)

    def _wanted_item(self, seen: Mapping[str, Any]) -> Optional[MapItem]:
        """Предмет карты на этой рамке — ближайший того же класса, — если его пора рассмотреть."""
        x, y, _ = seen["position_map"]

        def distance(item: MapItem) -> float:
            return math.hypot(item.x - x, item.y - y)

        same = [item for item in self._items if item.class_name == seen["class_name"] and item.state != GONE]
        # Место рамки неизвестно — там NaN, и сравнение ложно.
        near = [item for item in same if distance(item) <= self._layer.gate(item.extent_m)]
        item = min(near, key=distance, default=None)
        if item is None or item.item_id not in self._wanted:
            return None
        asked_at = self._asked.get(item.item_id, -math.inf)
        return item if self._clock() - asked_at >= self._params.pause_sec else None

    def _crop(self, seen: Mapping[str, Any], frame: Any) -> Optional[observe.Rect]:
        """Вырезка с Предметом; мелок, далёк или виден не целиком — ``None``."""
        box = observe.Box(seen["bbox_cx_px"], seen["bbox_cy_px"], seen["bbox_w_px"], seen["bbox_h_px"])
        if min(box.w, box.h) < self._params.min_side_px:
            return None
        if not self._params.min_distance_m <= seen["distance_m"] <= self._params.max_distance_m:
            return None
        if is_cut_off(camera_frame.detection(seen), frame.original_w, self._view):
            return None
        return observe.crop_rect(box, (frame.original_w, frame.original_h), observe.KIND_FRAME)

    def _check_faces(self, shot: _Shot) -> None:
        """Детектор лиц успел посмотреть туда же: никого рядом с Предметом нет — спросить модель."""
        if self._clock() - shot.taken_at < self._params.face_slack_sec:
            return
        self._shot = None
        if not any(self._shows(shot, message) for message in self._observations()):
            self._ask(shot)

    def _shows(self, shot: _Shot, message: Any) -> bool:
        """Человек или лицо из ``Observation`` — на этом снимке."""
        if message.class_name not in _PEOPLE or message.source != shot.source:
            return False
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if abs(stamp - shot.stamp) > self._params.face_slack_sec:
            return False
        return _overlap(shot.rect, _sides(message.bbox_cx_px, message.bbox_cy_px, message.bbox_w_px, message.bbox_h_px))

    def _ask(self, shot: _Shot) -> None:
        now = self._clock()
        if not self._budget.try_acquire(now):
            return
        self._asked[shot.item.item_id] = now
        self._asking = True
        left, top, right, bottom = shot.rect
        self._log(f"[предметы] показываю модели {_name(shot.item)}, снимок {right - left}×{bottom - top}")
        portraits_known = [item.portrait for item in self._items]
        taken = {name for one in portraits_known for name in (one.nickname, *one.former) if name}
        question = portraits.question(item_word(shot.item.class_name), sorted(taken | set(self._offered)))
        self._start(lambda: self._answers.put(self._answer(shot, question)))

    def _answer(self, shot: _Shot, question: str) -> portraits.Answer:
        """Что сказала модель; ждёт сеть, поэтому зовётся не в потоке узла."""
        stamp = round(shot.stamp, 3)
        said = ""
        try:
            jpeg = observe.encode_crop(shot.rgb, shot.rect)
            if jpeg is None:
                raise ValueError("снимок не закодировать")
            said = self._describe(jpeg, question, portraits.SCHEMA)
            answer = portraits.read(said, shot.item.item_id, stamp)
            return replace(answer, photo=_photo(shot)) if answer.matches_class == portraits.YES else answer
        except Exception as error:  # noqa: BLE001 — сеть, модель, разбор: что бы ни было, слой узнаёт причину
            quote = f"; ответ: «{persona.preview_raw(said)}»" if said else ""
            self._log(f"[предметы] {_name(shot.item)} не описан: {error!r}{quote}")
            return portraits.Answer(shot.item.item_id, stamp, trouble=f"модель не ответила: {error!r}")


def _name(item: MapItem) -> str:
    return f"{item.class_name} {item.item_id[:8]}"


def _photo(shot: _Shot) -> bytes:
    """Снимок Предмета для слоя; не уложился в предел — пусто."""
    for side in _PHOTO_SIDES:
        jpeg = observe.encode_crop(shot.rgb, shot.rect, side)
        if jpeg is not None and len(jpeg) <= _PHOTO_MAX_BYTES:
            return jpeg
    return b""


def _sides(cx: float, cy: float, width: float, height: float) -> _Sides:
    """Рамка по середине и размеру: левый, верхний, правый и нижний край."""
    return cx - width / 2.0, cy - height / 2.0, cx + width / 2.0, cy + height / 2.0


def _overlap(one: Sequence[float], other: Sequence[float]) -> bool:
    return one[0] < other[2] and other[0] < one[2] and one[1] < other[3] and other[1] < one[3]


def _area(rect: observe.Rect) -> int:
    left, top, right, bottom = rect
    return (right - left) * (bottom - top)


def attach(node: Any, env: Mapping[str, str]) -> Optional[ItemPortraits]:
    """Подключить описание Предметов к узлу детектора. Нельзя или нечем — ``None``, причина в журнале узла."""
    log = node.get_logger().info
    describe, why = vision_llm.describer_from_env(env, on_usage=lambda line: log(f"[предметы] {line}"))
    mode = (env.get(ENV_PRIVACY_MODE) or "").strip().lower()
    if mode != WORKSHOP:
        describe, why = None, f"{ENV_PRIVACY_MODE}={mode or '(пусто)'}, снимки облаку только при {WORKSHOP}"
    if describe is None:
        log(f"[предметы] описаний и кличек не будет: {why}")
        return None

    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: PLC0415 — модуль без ROS на импорте
    from rob_box_perception_msgs.msg import Observation  # noqa: PLC0415
    from std_msgs.msg import String  # noqa: PLC0415

    from rob_box_perception.utils.pull_subscription import PullQueue, never_called, pull_group  # noqa: PLC0415

    publisher = node.create_publisher(String, portraits.TOPIC, 10)
    observations = PullQueue(
        node,
        node.create_subscription(
            Observation, OBSERVATIONS_TOPIC, never_called, _OBSERVATIONS_DEPTH, callback_group=pull_group()
        ),
    )
    budget = vision_llm.budget_from_env(env, ENV_MAX_PER_HOUR, DEFAULT_MAX_PER_HOUR)
    made = ItemPortraits(describe, budget, observations.drain, lambda text: publisher.publish(String(data=text)), log)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, map_layer_status.TOPIC, lambda message: made.on_items(message.data), latched)
    log(f"[предметы] описания и клички: {why}, потолок {budget.per_window} вызовов в час")
    return made
