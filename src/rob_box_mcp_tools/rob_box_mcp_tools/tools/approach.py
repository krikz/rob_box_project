#!/usr/bin/env python3
"""approach.py - тул ``approach_person``: подъехать к человеку в кадре (#6035).

Повод - задание личности «увидел человека - подъезжай к нему сам и говори с ним» (прогон ТАРС 16.12.2026): ехать
личность умела только к сохранённым точкам, по координатам и «вперёд на N метров».

Тул смотрит в ``/perception/observations`` (``rob_box_perception_msgs/Observation``) - кто в кадре передней камеры,
выбирает человека (по имени - через службу лиц ``/perception/people``, иначе ближайшего), находит его точку на карте
и шлёт цель Nav2 тем же путём, что поездка по координатам: замок руля, сторож локализации, гашение контроллера,
фразы исхода. Как выбрать человека и куда поставить цель - ``core.approach`` (без ROS).

Темы, ``camera_info``, скан лидара и TF тул слушает только на время вызова (:class:`RosSensors`): постоянный
слушатель в узле mcp_server жёг CPU (``map_pose``, mcp-server-cpu-loop-2026-08-22).

Цель подъезда сначала проверяется планировщиком Nav2 (#6053, :class:`RosPathCheck`): прямая к человеку может упереться
в мебель, и тогда тул берёт запасную цель или только поворачивается к человеку (``core.approach.approach_options``).
"""

from __future__ import annotations

import math
import threading
import time
from contextlib import contextmanager
from typing import Any, Callable, Dict, Iterator, List, NamedTuple, Optional, Sequence, Tuple

from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose

from rob_box_dialog import knowledge as kn
from rob_box_dialog.about_only import about_only, nickname_of

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType, wait_future
from ..core import approach as ap
from ..core import find_person as fp
from ..core import known_person
from ..core.action_outcome import GOAL_STATUS_SUCCEEDED
from ..localization_watch import LocalizationWatch
from ..map_pose import BASE_FRAME, MapPose, MapPoseSource, OnDemandTf
from ..sightings_store import SightingsStore
from .navigation import (
    ControllerHalt,
    _lock_refusal,
    _pose_failure,
    _send_nav_goal,
    _with_target,
    nav_goal_watch,
    twist_mux_locks,
)
from . import people as people_tools

OBSERVATIONS_TOPIC = "/perception/observations"
#: Реальный пустой кадр детектора (``vision_hailo_node``): детектор жив, просто никого нет.
FRAME_CLEAR_TOPIC = "/vision/frame_clear"
CAMERA_INFO_TOPIC = "/camera/camera/color/camera_info"
SCAN_TOPIC = "/scan"

#: Сколько смотреть в наблюдения, с: кадры зрения идут 5 в секунду (цветной поток OAK-D, декодер HIL).
LOOK_S = 1.5
CAMERA_INFO_WAIT_S = 1.0
SCAN_WAIT_S = 1.0
TF_WAIT_S = 1.0
#: Срок самой поездки, с: подъезд - метры (на 0.2 м/с Nav2 восемь метров - 40 с). Вместе с ожиданиями до цели
#: (замок 2 с, служба лиц 6 с, кадры 1.5 с, поза 1.5 с, лидар и TF до 4 с) и гашением после неуспеха (``navigation``:
#: до 19 с) тул укладывается в срок класса движения ядра (120 с).
APPROACH_TRIP_TIMEOUT_S = 60.0

#: Цель словами, когда имени не назвали (слот ``{target}`` фраз исхода).
PERSON_WORD = "человек"

#: Действие планировщика Nav2: строится ли путь до цели подъезда - робота не трогая (#6053).
COMPUTE_PATH_ACTION = "compute_path_to_pose"
PLANNER_SERVER_WAIT_S = 1.0
PLANNER_ANSWER_S = 3.0
#: Весь перебор целей не дольше, с: дальше - поворот к человеку. Вместе с ожиданиями до цели и сроком поездки тул
#: остаётся в сроке класса движения ядра (120 с).
PLANNER_BUDGET_S = 8.0
#: ``goal_option`` данных, когда планировщик не достал ни одну цель и робот только повернулся к человеку.
GOAL_BLOCKED = "blocked"

# Виды отказа до поездки (поле ``outcome`` данных) и поля данных - контракт с ядром диалога: фразы исхода строит ядро
# по ним (``kn.APPROACH_TOOL_PHRASES``, rob_box_dialog_core 0.7.102), значения берутся оттуда.
APPROACH_NO_PERSON = kn.APPROACH_NO_PERSON
APPROACH_NOT_IN_VIEW = kn.APPROACH_NOT_IN_VIEW
APPROACH_UNKNOWN_NAME = kn.APPROACH_UNKNOWN_NAME
APPROACH_PEOPLE_UNAVAILABLE = kn.APPROACH_PEOPLE_UNAVAILABLE
APPROACH_VISION_SILENT = kn.APPROACH_VISION_SILENT
APPROACH_NO_RANGE = kn.APPROACH_NO_RANGE

#: ``вид -> (ошибка для журнала, подсказка модели)``; ``{target}`` - имя или «человек».
APPROACH_FAILURES: Dict[str, Tuple[str, str]] = {
    APPROACH_NO_PERSON: ("В кадре передней камеры нет человека", "Не вижу перед собой человека"),
    APPROACH_NOT_IN_VIEW: ("Человек с этим именем не узнан в кадре", "Не вижу перед собой: {target}"),
    APPROACH_UNKNOWN_NAME: ("Такого имени нет среди знакомых лиц", "Не знаю человека по имени {target}"),
    APPROACH_PEOPLE_UNAVAILABLE: (
        "Служба лиц /perception/people не ответила", "Не могу узнать лица: служба лиц молчит"
    ),
    APPROACH_VISION_SILENT: (
        "Зрение молчит: за окно ни наблюдений, ни пустых кадров", "Камера сейчас ничего не присылает"
    ),
    APPROACH_NO_RANGE: (
        "Нет ни глубины, ни лучей лидара в сторону человека", "Вижу человека, но не понимаю, как далеко он"
    ),
}


def _failure(kind: str, target: str, **extra: Any) -> MCPToolResult:
    """Отказ до поездки: вид исхода - в данных (по нему фраза), подсказка модели - готовая строка."""
    error, message = APPROACH_FAILURES[kind]
    data = {kn.NAV_OUTCOME_FIELD: kind, "reason": kind, kn.NAV_TARGET_FIELD: target, **extra}
    return MCPToolResult(success=False, error=error, message=message.format(target=target), data=data)


def person_fields(field: str, label: str) -> Dict[str, Any]:
    """Кого нашли, в данных тула: по имени - ``name``; по кличке лица (``epithet``) - имени нет, а кличка под ключом
    ``about_only``: робот зовёт ею человека только в рассказе о нём другим, самому ему - никогда (ADR-0164 §4.1).
    ``name: None`` - явно: фразы ядра берут поле из данных поверх аргументов вызова, а там та же кличка.
    """
    if field == "name":
        return {kn.APPROACH_NAME_FIELD: label}
    return {kn.APPROACH_NAME_FIELD: None, **about_only(label)}


def absent_fields(who: Dict[str, Any]) -> Dict[str, Any]:
    """Те же поля, когда человека перед роботом нет («Седой усач сейчас не в кадре…»): это рассказ о нём другому, и
    кличка в нём - имя."""
    return {**who, kn.APPROACH_NAME_FIELD: who.get(kn.APPROACH_NAME_FIELD) or nickname_of(who) or None}


def seen_hint(fields: Dict[str, Any]) -> str:
    """Хвост подсказки модели: «. Последний раз видел <когда> у точки «<точка>»» по полям
    ``core.find_person.last_seen``; встреч нет - пусто."""
    words = fields.get(kn.FIND_SEEN_WORDS_FIELD)
    if not words:
        return ""
    place = fields.get(kn.FIND_SEEN_PLACE_FIELD)
    return f". Последний раз видел {words}" + (f" у точки «{place}»" if place else "")


# ============================================================
# Журнал встреч (#6146) и точки реестра: «где видел последний раз» (функции модуля - бюджет класса, ADR-0145)
# ============================================================


def journal_store(tool: Any) -> Any:
    """Журнал встреч тула (``_journal_factory``): открывается при первом чтении - база реестра могла быть недоступна
    при старте сервера. Нет фабрики или не открылся - ``None``."""
    if getattr(tool, "_journal", None) is None:
        factory = getattr(tool, "_journal_factory", None)
        if factory is None:
            return None
        try:
            tool._journal = factory()
        except Exception as exc:  # noqa: BLE001 - нет журнала = не знаю, где видел, а не падение тула
            tool.log_warning(f"🔎 журнал встреч не открыт: {exc}")
            return None
    return tool._journal


def waypoint_list(tool: Any) -> List[Dict[str, Any]]:
    """Точки реестра тула (``_waypoints``); нет или не прочитались - пусто: «где видел» - только словами времени."""
    waypoints = getattr(tool, "_waypoints", None)
    if waypoints is None:
        return []
    try:
        return list(waypoints.list_waypoints())
    except Exception as exc:  # noqa: BLE001
        tool.log_warning(f"🔎 точки реестра не прочитаны: {exc}")
        return []


def last_seen_fields(tool: Any, ids: Sequence[str]) -> Dict[str, Any]:
    """Когда и где журнал встреч видел этих людей последний раз на активной карте (поля
    ``core.find_person.last_seen``); журнала, карты или встреч нет - пусто, отказ как раньше."""
    store = journal_store(tool)
    if store is None or not ids:
        return {}
    try:
        map_id = store.active_map_id()
        rows = store.visits(map_id, list(ids)) if map_id else []
    except Exception as exc:  # noqa: BLE001
        tool.log_warning(f"🔎 журнал встреч не прочитан: {exc}")
        return {}
    return dict(fp.last_seen(rows, time.time(), waypoint_list(tool)))


#: Список лиц по всем страницам - в модуле ``people`` (им пользуется и ``observe``); имена здесь - для тестов
#: и старых вызовов.
PEOPLE_PAGES_MAX = people_tools.PEOPLE_PAGES_MAX
all_people = people_tools.all_people


# ============================================================
# Сообщения ROS -> core.approach
# ============================================================


def _point(point: Any, status: str) -> Optional[ap.Vec3]:
    """Точка наблюдения в кадре со статусом ``ok``; иначе (или NaN) - ``None``."""
    if status != "ok" or point is None:
        return None
    values = (float(point.x), float(point.y), float(point.z))
    return values if all(math.isfinite(v) for v in values) else None


def _stamp_s(header: Any) -> float:
    """Штамп сообщения, с."""
    return float(header.stamp.sec) + float(header.stamp.nanosec) * 1e-9


def sighting_from_message(message: Any) -> ap.Sighting:
    """``Observation`` -> :class:`core.approach.Sighting`."""
    header = message.header
    return ap.Sighting(
        class_name=str(message.class_name),
        source=str(message.source),
        stamp=_stamp_s(header),
        frame_id=str(header.frame_id),
        bbox=(float(message.bbox_cx_px), float(message.bbox_cy_px), float(message.bbox_w_px), float(message.bbox_h_px)),
        image=(int(message.image_width), int(message.image_height)),
        confidence=float(message.confidence),
        candidate_id=str(message.candidate_id or ""),
        base=_point(message.position_base_link, str(message.base_link_status)),
        map=_point(message.position_map, str(message.map_status)),
    )


def intrinsics_from_camera_info(message: Any) -> Optional[ap.Intrinsics]:
    """``camera_info.k`` -> :class:`core.approach.Intrinsics`; нулевая матрица - ``None``."""
    k = [float(v) for v in getattr(message, "k", ())]
    if len(k) != 9 or k[0] <= 0.0 or k[4] <= 0.0:
        return None
    return ap.Intrinsics(k[0], k[4], k[2], k[5], int(message.width), int(message.height))


def scan_from_message(message: Any) -> ap.Scan:
    """``LaserScan`` -> :class:`core.approach.Scan`."""
    return ap.Scan(
        frame_id=str(message.header.frame_id),
        angle_min=float(message.angle_min),
        angle_increment=float(message.angle_increment),
        range_min=float(message.range_min),
        range_max=float(message.range_max),
        ranges=[float(r) for r in message.ranges],
        stamp=_stamp_s(message.header),
    )


def read_messages(node: Any, msg_type: Any, topic: str, seconds: float, limit: Optional[int] = None) -> List[Any]:
    """Сообщения темы за ``seconds`` (или первые ``limit``): подписка только на время чтения.

    QoS - как у датчиков (best effort): такой подписчик совместим и с надёжным издателем, и с датчиком best effort.
    Обратные вызовы обслуживает ``MultiThreadedExecutor`` узла в других потоках, пока поток тула ждёт.
    """
    from rclpy.qos import qos_profile_sensor_data  # noqa: PLC0415 - лениво: модуль импортируется в CI без ROS

    got: List[Any] = []
    enough = threading.Event()

    def on_message(message: Any) -> None:
        got.append(message)
        if limit is not None and len(got) >= limit:
            enough.set()

    subscription = node.create_subscription(msg_type, topic, on_message, qos_profile_sensor_data)
    try:
        enough.wait(seconds)
    finally:
        node.destroy_subscription(subscription)
    return got[:limit] if limit is not None else list(got)


class RosSensors:
    """Кадры зрения, камера, лидар и TF для подъезда - по запросу, подписки снимаются сразу после."""

    def __init__(self, node: Any, open_tf: Optional[Callable[[], Any]] = None) -> None:
        self._node = node
        self._open_tf = open_tf if open_tf is not None else (lambda: OnDemandTf(node))

    def observations(self, seconds: float) -> Tuple[List[ap.Sighting], bool]:
        """Наблюдения за ``seconds`` и «зрение живо» (были наблюдения или пустые кадры)."""
        from rob_box_perception_msgs.msg import Observation  # noqa: PLC0415 - ROS-типы только в рантайме ноды
        from std_msgs.msg import String  # noqa: PLC0415

        cleared: List[Any] = []
        clear_subscription = self._node.create_subscription(String, FRAME_CLEAR_TOPIC, cleared.append, 10)
        try:
            messages = read_messages(self._node, Observation, OBSERVATIONS_TOPIC, seconds)
        finally:
            self._node.destroy_subscription(clear_subscription)
        return [sighting_from_message(m) for m in messages], bool(messages or cleared)

    def camera(self, seconds: float) -> Optional[ap.Intrinsics]:
        from sensor_msgs.msg import CameraInfo  # noqa: PLC0415

        messages = read_messages(self._node, CameraInfo, CAMERA_INFO_TOPIC, seconds, limit=1)
        return intrinsics_from_camera_info(messages[0]) if messages else None

    def scan(self, seconds: float) -> Optional[ap.Scan]:
        from sensor_msgs.msg import LaserScan  # noqa: PLC0415

        messages = read_messages(self._node, LaserScan, SCAN_TOPIC, seconds, limit=1)
        return scan_from_message(messages[0]) if messages else None

    def transforms(self, target: str, sources: Sequence[str]) -> Dict[str, Any]:
        """Трансформы ``target ← source`` одним сеансом TF; не нашёлся - источника нет в ответе."""
        found: Dict[str, Any] = {}
        session = self._open_tf()
        try:
            for source in dict.fromkeys(sources):
                try:
                    found[source] = session.latest(target, source, TF_WAIT_S)
                except Exception as exc:  # noqa: BLE001 - нет трансформа = нет точки, а не падение тула
                    self._node.get_logger().warning(f"#6035 нет TF {target} ← {source}: {exc}")
        finally:
            session.close()
        return found


class PathVerdict(NamedTuple):
    """Ответ планировщика о цели: путь есть (``True``), нет (``False``), спросить не у кого (``None``); длина, м."""

    reachable: Optional[bool]
    length_m: float = 0.0
    #: Сам путь: от робота до цели.
    path: Tuple[ap.Vec2, ...] = ()


class RosPathCheck:
    """Строит ли планировщик Nav2 путь до цели (``nav2_msgs/action/ComputePathToPose``), робота не трогая.

    Клиент действия постоянный: заводится при первом переборе целей (:meth:`session`) и больше не снимается. Временный
    клиент снимался из потока тула, пока исполнитель mcp_server в другом потоке ждал его статус, и rclpy Humble ронял
    исполнитель (стенд HIL 19.12.2026: «#5631 сущность снята на ходу» в 00:24 и 00:28Z, сервер оглох в 02:17Z — ответ
    Nav2 на цель и замки twist_mux до него не доходили, — и упал в 02:28Z на «action client pointer is invalid»).
    Постоянный клиент слушает только статусы планировщика (обратной связи у ``ComputePathToPose`` нет) — несколько
    коротких сообщений в секунду, пока Nav2 перепланирует поездку. Планировщик берёт старт из позы робота
    (``use_start=False``) и тот же глобальный костмап, что у поездки: цель в препятствии он отвергнет сразу.
    """

    def __init__(self, node: Any) -> None:
        self._node = node
        self._client: Any = None
        self._lock = threading.Lock()

    @contextmanager
    def session(self) -> Iterator[Callable[[ap.Vec2, float, str], PathVerdict]]:
        from nav2_msgs.action import ComputePathToPose  # noqa: PLC0415 - ROS-типы только в рантайме ноды

        with self._lock:
            if self._client is None:
                self._client = ActionClient(self._node, ComputePathToPose, COMPUTE_PATH_ACTION)
            client = self._client
        yield lambda goal, heading, frame_id: self._ask(client, ComputePathToPose, goal, heading, frame_id)

    def _ask(self, client: Any, action: Any, goal: ap.Vec2, heading: float, frame_id: str) -> PathVerdict:
        if not client.wait_for_server(timeout_sec=PLANNER_SERVER_WAIT_S):
            return PathVerdict(None)
        request = action.Goal()
        request.goal.header.frame_id = frame_id
        request.goal.header.stamp = self._node.get_clock().now().to_msg()
        request.goal.pose.position.x = float(goal[0])
        request.goal.pose.position.y = float(goal[1])
        request.goal.pose.orientation.z = math.sin(heading / 2.0)
        request.goal.pose.orientation.w = math.cos(heading / 2.0)
        request.use_start = False
        sent = client.send_goal_async(request)
        if not wait_future(sent, PLANNER_ANSWER_S) or sent.result() is None or not sent.result().accepted:
            return PathVerdict(None)
        handle = sent.result()
        answer = handle.get_result_async()
        if not wait_future(answer, PLANNER_ANSWER_S) or answer.result() is None:
            handle.cancel_goal_async()
            return PathVerdict(None)
        outcome = answer.result()
        poses = list(outcome.result.path.poses) if outcome.status == GOAL_STATUS_SUCCEEDED else []
        if not poses:
            return PathVerdict(False)
        path = tuple((p.pose.position.x, p.pose.position.y) for p in poses)
        return PathVerdict(True, ap.path_length(path), path)


def look_around(tool: "ApproachPersonTool", said: str, ids: Optional[Sequence[str]]):
    """``(к кому ехать, все наблюдения, живо ли зрение)``. Никого не видно, а звали «ко мне» - повернуться на голос и посмотреть ещё раз
    (``voice_turn``, #7608); не повернулся - его отказ. Функция модуля - бюджет класса, ADR-0145."""
    sightings, heard = tool._sensors.observations(LOOK_S)
    place = None if said else tool._raised()
    sighting = ap.pick_target(sightings, ids, place)
    if sighting is not None and place is not None:
        tool.log_info(f"✋ подъезжаю к тому, кто поднял руку: место в кадре {place:+.2f}")
    turned = tool._to_voice() if sighting is None and heard and not said else None
    if turned is None:
        return sighting, sightings, heard
    if not turned.success:
        return turned
    sightings, heard = tool._sensors.observations(LOOK_S)
    return ap.pick_target(sightings), sightings, heard


# ============================================================
# ApproachPersonTool
# ============================================================


class ApproachPersonTool(MCPTool):
    """Подъехать к человеку в кадре передней камеры и встать к нему лицом."""

    event_source = "action:/navigate_to_pose"
    #: Сторож локализации, замки руля и сторож чужих целей - как у поездки по координатам; ставит ``__init__``.
    localization_watch: Optional[LocalizationWatch] = None
    #: Где в кадре тот, кто только что поднял руку (``hand_look.HandLook.place``); ставит ``__init__``.
    _raised: Callable[[], Optional[float]] = staticmethod(lambda: None)
    #: Никого не видно - повернуться туда, откуда позвали (``voice_turn.VoiceTurn``); ставит ``__init__``.
    _to_voice: Callable[[], Optional[MCPToolResult]] = staticmethod(lambda: None)

    def __init__(
        self,
        node: Any,
        pose_source: Optional[Callable[[], MapPose]] = None,
        people_call: Optional[people_tools.PeopleCall] = None,
        sensors: Optional[RosSensors] = None,
        path_check: Optional[RosPathCheck] = None,
        waypoint_store: Any = None,
        journal_factory: Optional[Callable[[], Any]] = None,
        raised: Callable[[], Optional[float]] = lambda: None,
        to_voice: Callable[[], Optional[MCPToolResult]] = lambda: None,
    ) -> None:
        super().__init__(node)
        self._raised = raised
        self._to_voice = to_voice
        self.nav_client = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self.controller_halt = ControllerHalt(node)
        self.localization_watch = LocalizationWatch(node)
        self.twist_locks = twist_mux_locks(node)
        self.goal_watch = nav_goal_watch(node)
        self._pose_source = pose_source if pose_source is not None else MapPoseSource(lambda: OnDemandTf(node))
        self._people = people_call if people_call is not None else people_tools.ros_people_call(node)
        self._sensors = sensors if sensors is not None else RosSensors(node)
        self._path_check = path_check if path_check is not None else RosPathCheck(node)
        #: Точки реестра и журнал встреч (#6146): «где видел последний раз» в отказе «не в кадре» и поиск
        #: ``find_person``. Журнал открывается при первом чтении: база реестра могла быть недоступна при старте.
        self._waypoints = waypoint_store
        self._journal_factory = journal_factory if journal_factory is not None else SightingsStore
        self._journal: Any = None

    @property
    def name(self) -> str:
        return "approach_person"

    @property
    def description(self) -> str:
        return (
            "Подъехать к человеку, которого робот видит передней камерой, и встать к нему лицом. "
            "Звать на «подъедь ко мне», «иди сюда», «подъезжай к человеку», «подойди к Маше». "
            "name - имя или кличка знакомого человека; «ко мне», «к человеку», «к нему» - без имени: тогда ближайший "
            "в кадре, а позвали сбоку или сзади - сам повернётся на голос. "
            "Человека не видно - тул так и скажет (и когда и где видел его последний раз), сам не ищет: искать - "
            "find_person. "
            "Человек на другой точке («поезжай в аудиторию 101 и подъедь к человеку») - одной командой: сначала "
            "поездка к точке, следом approach_person - он поедет по приезде."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="name",
                type="string",
                description=(
                    "Имя или кличка знакомого человека в именительном падеже («Маша», а не «Маше»). Пусто - ближайший "
                    "человек в кадре."
                ),
                required=False,
                default="",
            ),
            # Числа - литералами: каталог тулов строится разбором исходника (tools/gen_tool_catalog.py); равенство
            # константам core.approach проверяет тест #6035.
            MCPToolParameter(
                name="distance",
                type="number",
                description="На каком расстоянии от человека остановиться, м (по умолчанию 1.2).",
                required=False,
                default=1.2,
                minimum=0.9,
                maximum=3.0,
            ),
        ]

    @property
    def slice(self) -> str:
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.LONG

    def execute(self, name: str = "", distance: float = ap.STOP_DISTANCE_M) -> MCPToolResult:
        said = (name or "").strip()
        target = said or PERSON_WORD
        stop_m = ap.clamp_stop_distance(distance)
        self.log_info(f"Подъезд к человеку: {target}, остановка в {stop_m:.1f} м")

        refusal = _lock_refusal(self, f"Подъезд ({target}) не начат")
        if refusal is not None:
            return _with_target(refusal, target)
        found = self._find(said, target)
        if isinstance(found, MCPToolResult):
            return found
        sighting, who, sightings = found
        return self._approach_seen(sighting, who, sightings, target, stop_m)

    def _approach_seen(
        self,
        sighting: ap.Sighting,
        who: Dict[str, Any],
        sightings: Sequence[ap.Sighting],
        target: str,
        stop_m: float,
        extra: Optional[Dict[str, Any]] = None,
        timeout: float = APPROACH_TRIP_TIMEOUT_S,
    ) -> MCPToolResult:
        """Подъезд к увиденному: точка человека на карте → цель (проверка планировщиком) → поездка.

        ``who`` - кто это (:func:`person_fields`). ``extra`` - поля данных поверх полей подъезда (``find_person``: где
        нашёл, сколько мест объехал); ``timeout`` - срок поездки (у ``find_person`` дольше: поиск - поздний итог,
        потолок класса движения на него не действует).
        """
        located = self._locate(sighting, target, sightings)
        if isinstance(located, MCPToolResult):
            return _with_target(located, target, **(extra or {}))
        pose, person, source = located
        robot = (pose.x, pose.y)
        stop_m, view = self._stop_for_view(sighting, pose, person, stop_m, target)
        options = ap.approach_options(robot, pose.theta or 0.0, person, stop_m)
        plan, choice = self._choose(options, robot, pose.frame_id, target)
        fields = {
            **who,
            "person_id": sighting.candidate_id[:8] or None,
            "class_name": sighting.class_name,
            "position_source": source,
            "person": {"x": round(person[0], 3), "y": round(person[1], 3), "frame_id": pose.frame_id},
            "distance_before_m": round(plan.distance_m, 3),
            "travel_m": round(plan.travel_m, 3),
            "stop_distance_m": round(stop_m, 2),
            kn.APPROACH_TURN_ONLY_FIELD: plan.turn_only,
            **view,
            **choice,
            **(extra or {}),
        }
        return self._drive(plan, pose.frame_id, target, fields, timeout)

    def _stop_for_view(
        self, sighting: ap.Sighting, pose: MapPose, person: ap.Vec2, stop_m: float, target: str
    ) -> Tuple[float, Dict[str, Any]]:
        """``(дистанция остановки, поля данных)``: не ближе той, где лицо (верх бокса) ещё в кадре (#6151).

        Запись шлема 18.12.2026: ``find_person`` встал в 1,2 м от стоящего Петра Сергеевича, и лицо ушло выше кадра -
        ни узнавания, ни карточки на мостике. Ограничение дальше ``stop_m`` - остановка на нём, но не дальше
        :data:`core.approach.STOP_DISTANCE_MAX_M`. Нет ``camera_info`` или TF камеры - ``stop_m`` как есть.
        """
        camera = self._sensors.camera(CAMERA_INFO_WAIT_S)
        frames = self._sensors.transforms(BASE_FRAME, (sighting.frame_id,)) if camera is not None else {}
        transform = frames.get(sighting.frame_id)
        if camera is None or transform is None:
            return stop_m, {"view_check": "unavailable"}
        person_base = ap.map_to_base(person, (pose.x, pose.y), pose.theta or 0.0)
        need = ap.stop_for_view(sighting, camera, transform, person_base)
        if need is None:
            return stop_m, {}
        fields: Dict[str, Any] = {"stop_for_view_m": round(need, 2)}
        if need <= stop_m:
            return stop_m, fields
        used = min(ap.STOP_DISTANCE_MAX_M, need)
        self.log_info(f"🙂 {target}: лицо в кадре только с {need:.2f} м - встану в {used:.2f} м, а не в {stop_m:.2f} м")
        return used, {**fields, "stop_requested_m": stop_m}

    def _choose(self, options: Sequence[ap.ApproachPlan], robot: ap.Vec2, frame_id: str, target: str):
        """``(план, поля данных)``: первый план, до цели которого планировщик Nav2 строит путь без объезда
        (:func:`core.approach.detour_ok`); не строит ни до одной - поворот к человеку на месте (#6053).

        Один план (человек рядом, только поворот) - проверять нечего. Спросить не у кого (проверки нет, сервер
        планировщика молчит на первой же цели) - прямая, как до #6053: пусть решает Nav2. Перебор не дольше
        :data:`PLANNER_BUDGET_S`.
        """
        check = getattr(self, "_path_check", None)
        first = options[0]
        if check is None or first.turn_only:
            return first, {"goal_option": first.option}
        started = time.monotonic()
        checks = 0
        with check.session() as ask:
            for plan in options[:-1]:
                if checks and time.monotonic() - started > PLANNER_BUDGET_S:
                    break
                verdict = ask(plan.goal, plan.heading, frame_id)
                checks += 1
                self.log_info(
                    f"🧭 {target}: цель {plan.option} ({plan.goal[0]:.2f}, {plan.goal[1]:.2f}) - "
                    f"{'путь ' + format(verdict.length_m, '.2f') + ' м' if verdict.reachable else verdict.reachable}"
                )
                if verdict.reachable is None:
                    if checks == 1:
                        return first, {"goal_option": first.option, "goal_check": "unavailable"}
                    break
                if verdict.reachable and ap.detour_ok(robot, plan.goal, verdict.length_m):
                    fields = {"goal_option": plan.option, "goal_checks": checks, "path_m": round(verdict.length_m, 2)}
                    return plan, fields
        return options[-1], {"goal_option": GOAL_BLOCKED, "goal_checks": checks}

    def _find(self, said: str, target: str):
        """К кому ехать: ``(наблюдение, поля данных о человеке, все наблюдения окна)`` или отказ."""
        ids, who = None, {kn.APPROACH_NAME_FIELD: None}
        if said:
            named = self._ids_for(said)
            if isinstance(named, MCPToolResult):
                return named
            who, ids = named
        looked = look_around(self, said, ids)
        if isinstance(looked, MCPToolResult):
            return _with_target(looked, target)
        sighting, sightings, heard = looked
        if sighting is not None:
            return sighting, who, sightings
        if not heard:
            return _failure(APPROACH_VISION_SILENT, target)
        seen = sorted({s.class_name for s in sightings})
        if not said:
            return _failure(APPROACH_NO_PERSON, target, seen=seen, **who)
        # Стенд 17.12 23:13Z: «доложи Петру Сергеевичу» из санузла - «не в кадре», и только. Где видел последний раз -
        # в данных (фраза ядра 0.7.136 «…последний раз видел его в холле пять минут назад. Поискать?») и в подсказке.
        last = last_seen_fields(self, ids or [])
        failure = _failure(APPROACH_NOT_IN_VIEW, target, seen=seen, **absent_fields(who), **last)
        failure.message += seen_hint(last)
        return failure

    def _ids_for(self, said: str):
        """Имя -> ``(поля данных о человеке, id записей лиц с этим именем)`` по списку службы лиц или отказ.

        Сначала имена, потом клички (``epithet``): лицо без имени робот называет кличкой («Седой усач»), и так же его
        может назвать человек или ТАРС. Что из этого в данных - :func:`person_fields`.
        """
        ok, reason, people = all_people(self._people)
        if not ok:
            return _failure(APPROACH_PEOPLE_UNAVAILABLE, said, owner_reason=reason or people_tools.OWNER_UNAVAILABLE)
        rows = [row for row in people if row.get("id")]
        candidates: List[str] = []
        for field in ("name", "epithet"):
            labels = sorted({str(row[field]) for row in rows if row.get(field)})
            match = known_person.named(said, labels)
            if match.name is not None:
                ids = [str(row["id"]) for row in rows if row.get(field) == match.name]
                return person_fields(field, match.name), ids
            candidates.extend(match.candidates)
        return _failure(APPROACH_UNKNOWN_NAME, said, candidates=candidates)

    def _locate(self, sighting: ap.Sighting, target: str, sightings: Sequence[ap.Sighting] = ()):
        """``(поза робота, точка человека в карте, откуда точка)`` или отказ."""
        pose = self._pose_source()
        if not pose.ok:
            return _with_target(_pose_failure(pose, "Не поехал: не знаю, где стою на карте"), target)
        robot, yaw = (pose.x, pose.y), pose.theta or 0.0
        if sighting.map is not None:
            return pose, (sighting.map[0], sighting.map[1]), ap.SOURCE_MAP
        if sighting.base is not None:
            return pose, ap.base_to_map((sighting.base[0], sighting.base[1]), robot, yaw), ap.SOURCE_BASE
        point, detail = self._lidar_point(ap.body_box(sighting, sightings))
        if point is None:
            self.log_warning(f"#6035 до человека не достать: {detail}")
            return _failure(APPROACH_NO_RANGE, target, detail=detail)
        return pose, ap.base_to_map(point, robot, yaw), ap.SOURCE_LIDAR

    def _lidar_point(self, sighting: ap.Sighting):
        """Без глубины: направление по боксу и ``camera_info``, дальность по лидару. ``(точка базы, пояснение)``."""
        camera = self._sensors.camera(CAMERA_INFO_WAIT_S)
        if camera is None:
            return None, f"нет {CAMERA_INFO_TOPIC}"
        scan = self._sensors.scan(SCAN_WAIT_S)
        if scan is None:
            return None, f"нет {SCAN_TOPIC}"
        frames = self._sensors.transforms(BASE_FRAME, (sighting.frame_id, scan.frame_id))
        missing = [frame for frame in (sighting.frame_id, scan.frame_id) if frame not in frames]
        if missing:
            return None, f"нет TF {BASE_FRAME} ← {', '.join(missing)}"
        bearing = ap.bbox_bearing(sighting, camera, frames[sighting.frame_id])
        distance = ap.lidar_range(scan, frames[scan.frame_id], bearing)
        if distance is None:
            return None, f"нет лучей лидара на {math.degrees(bearing.angle):.0f}°"
        return ap.point_on_bearing(bearing, distance), ""

    def _drive(self, plan: ap.ApproachPlan, frame_id: str, target: str, fields: Dict[str, Any],
               timeout: float = APPROACH_TRIP_TIMEOUT_S) -> MCPToolResult:
        """Цель Nav2 по плану - тем же путём, что поездка по координатам."""
        self.log_info(
            f"🧍 {target}: {plan.distance_m:.2f} м, {'поворот' if plan.turn_only else f'еду {plan.travel_m:.2f} м'}"
            f" ({fields['position_source']})"
        )
        result = _send_nav_goal(
            self.nav_client,
            self.node,
            plan.goal[0],
            plan.goal[1],
            plan.heading,
            frame_id=frame_id,
            timeout=timeout,
            halt=self.controller_halt,
            localization=self.localization_watch,
            watch=getattr(self, "goal_watch", None),
        )
        goal = {"x": round(plan.goal[0], 3), "y": round(plan.goal[1], 3), "theta": round(plan.heading, 3)}
        _with_target(result, target, goal=goal, **fields)
        if result.success:
            result.message = _arrival_message(
                plan.turn_only, fields.get(kn.APPROACH_NAME_FIELD), fields.get("goal_option") == GOAL_BLOCKED
            )
            self.log_info(f"✅ Подъезд ({target}) завершён: {result.data.get(kn.NAV_ARRIVAL_FIELD)}")
        return result


def _arrival_message(turn_only: bool, person_name: Optional[str], blocked: bool = False) -> str:
    """Подсказка модели по успеху: доехал или только повернулся, и к кому; ``blocked`` - ближе не проехать."""
    verb = "Повернулся" if turn_only else "Подъехал"
    said = f"{verb}: {person_name} передо мной" if person_name else f"{verb} к человеку"
    return f"Ближе не проехать (путь занят). {said}" if blocked else said
