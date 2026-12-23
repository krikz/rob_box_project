#!/usr/bin/env python3
"""face_group.py - тул ``face_group``: повернуться на месте к людям рядом (#6270, гид).

Просьба ``vector3`` 19.12.2026 после пробы гида на стенде: робот приезжает к месту экскурсии, а группа идёт сзади;
слепой разворот ``move_direction`` на 180° не знает, где гости на самом деле (на встрече они сбоку-сзади от старта).
Тул находит людей лидаром (``core.face_group``: точки скана там, где на карте свободно) и поворачивается к середине
группы действием ``spin`` - тем же путём, что поворот ``move_direction`` (#6137): замки ``twist_mux``, снятие идущей
поездки, постоянный клиент действия. Людей не видно - разворот на 180° (группа обычно позади), ``source=default``.
С ``turn=false`` только считает людей вокруг и называет, где они, не поворачиваясь.

Группа - те, кто шёл следом: люди у направления на след робота (где он был 1,5 м назад), там никого - группа по
направлению у следа или самая большая. След - точки ``/odom`` (ICP-одометрия rtabmap), подписка постоянная с запуска
сервера: след нужен до первого вызова; подписка - через подачу телеметрии сервера (``telemetry_feed``, #6604), не в его
исполнителе. Стенд №92: без следа робот у аудитории 101 повернулся к трём студентам, а гость стоял позади.

Карта - ``/rtabmap/map``, та же, что у статического слоя Nav2. Подписка постоянная, заводится при первом вызове: карта
приходит сохранённой (transient local) и меняется редко, а подписка, снятая на ходу, роняла исполнитель mcp_server.

Ядро диалога знает тул с 0.7.169 (класс действия, владелец, фразы, срез экскурсии и хода остановки): тул открыт
личности (``llm_visible``) вместе с пином ядра.
"""

from __future__ import annotations

import collections
import math
import threading
import time
from typing import Any, Callable, Dict, List, NamedTuple, Optional, Tuple

from .. import telemetry_feed
from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from ..core import approach as ap
from ..core import face_group as fg
from ..core.action_outcome import CANCEL_CONFIRMED, classify_cancel_response
from ..core.localization_check import LIMITS as LOCALIZATION_LIMITS
from ..map_pose import BASE_FRAME, MapPoseSource, OnDemandTf
from ..motion_calls import CALLS
from . import approach as approach_tools
from . import nav_behaviors as nb
from . import navigation as nav_tools

MAP_TOPIC = "/rtabmap/map"
#: Сколько ждать карту при первом вызове (дальше она уже есть), с.
MAP_WAIT_S = 2.0
#: След робота - ICP-одометрия rtabmap (``odom_topic:=/odom``, 10 Гц), как у сторожа локализации.
TRAIL_TOPIC = "/odom"
#: Точка следа - через столько пути, м; хранится столько точек (30 м пути).
TRAIL_STEP_M = 0.1
TRAIL_POINTS = 300
#: Скачок позы одометрии больше этого между соседними точками - сброс одометрии, след начинается заново, м.
TRAIL_JUMP_M = 1.0
#: След старше этого - уже не путь, по которому за роботом шли: робот стоял (стенд №93: экскурсия началась у
#: аудитории 101, где робот простоял после прошлой пробы, и старый след повернул его к случайному человеку), с.
TRAIL_FRESH_S = 60.0
#: Уже смотрим на людей - не поворачиваемся, рад (10°).
FACING_TOLERANCE_RAD = math.radians(10.0)
#: Откуда направление: люди по лидару или разворот по умолчанию.
SOURCE_LIDAR = "lidar"
SOURCE_DEFAULT = "default"
PEOPLE_FIELD = "people"
SOURCE_FIELD = "source"


def grid_from_message(message: Any) -> fg.MapGrid:
    """``nav_msgs/OccupancyGrid`` -> :class:`core.face_group.MapGrid`."""
    info = message.info
    return fg.MapGrid(
        resolution=float(info.resolution),
        origin_x=float(info.origin.position.x),
        origin_y=float(info.origin.position.y),
        width=int(info.width),
        height=int(info.height),
        data=list(message.data),
    )


class MapListener:
    """Последняя карта :data:`MAP_TOPIC`; подписка постоянная, с первого запроса."""

    def __init__(self, node: Any) -> None:
        self._node = node
        self._subscription: Any = None
        self._grid: Optional[fg.MapGrid] = None
        self._got = threading.Event()
        self._lock = threading.Lock()

    def latest(self, wait_s: float) -> Optional[fg.MapGrid]:
        with self._lock:
            if self._subscription is None:
                from nav_msgs.msg import OccupancyGrid  # noqa: PLC0415 - ROS-типы только в рантайме ноды
                from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: PLC0415

                qos = QoSProfile(
                    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
                )
                self._subscription = self._node.create_subscription(OccupancyGrid, MAP_TOPIC, self._on_map, qos)
        self._got.wait(wait_s)
        return self._grid

    def _on_map(self, message: Any) -> None:
        self._grid = grid_from_message(message)
        self._got.set()


def scan_points_in_map(scan: ap.Scan, laser_in_base: Any, robot: fg.Vec2, yaw: float) -> List[Optional[fg.Vec2]]:
    """Точки скана в кадре карты по порядку лучей; луч без дальности - ``None`` (рвёт кучку людей)."""
    points: List[Optional[fg.Vec2]] = []
    for index, value in enumerate(scan.ranges):
        if not math.isfinite(value) or not scan.range_min <= value <= scan.range_max:
            points.append(None)
            continue
        angle = scan.angle_min + index * scan.angle_increment
        base = laser_in_base.apply((value * math.cos(angle), value * math.sin(angle), 0.0))
        points.append(ap.base_to_map((float(base[0]), float(base[1])), robot, yaw))
    return points


def _yaw(orientation: Any) -> float:
    return math.atan2(
        2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
        1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z),
    )


class OdomTrail:
    """След робота по ``/odom``: точка через :data:`TRAIL_STEP_M` пути; потерянные кадры одометрии не пишутся.

    Робот не двигался дольше :data:`TRAIL_FRESH_S` - следа нет: те, кто рядом, за ним не шли.
    """

    def __init__(self, node: Any = None, clock: Callable[[], float] = time.monotonic) -> None:
        self._points: Any = collections.deque(maxlen=TRAIL_POINTS)
        self._pose: Optional[Tuple[float, float, float]] = None
        self._moved_at: Optional[float] = None
        self._clock = clock
        self._lock = threading.Lock()
        if node is not None:
            from nav_msgs.msg import Odometry  # noqa: PLC0415 - ROS-типы только в рантайме ноды

            # Через подачу телеметрии сервера (#6604): /odom 10 Гц не будит его большой исполнитель.
            telemetry_feed.subscribe(node, Odometry, TRAIL_TOPIC, self.on_odom, 10)

    def on_odom(self, message: Any) -> None:
        covariance = float(message.pose.covariance[0])
        if not math.isfinite(covariance) or covariance >= LOCALIZATION_LIMITS.odom_lost_covariance:
            return  # кадр rtabmap без лидарной привязки (9999) или сброс одометрии (19998)
        pose = message.pose.pose
        point = (float(pose.position.x), float(pose.position.y))
        with self._lock:
            last = self._points[-1] if self._points else None
            if last is not None and math.dist(last, point) > TRAIL_JUMP_M:
                self._points.clear()
                last = None
            if last is None or math.dist(last, point) >= TRAIL_STEP_M:
                self._points.append(point)
                self._moved_at = self._clock()
            self._pose = (point[0], point[1], _yaw(pose.orientation))

    def relative(self) -> Optional[float]:
        """Направление на след относительно курса робота, рад; робот не отъезжал на 1,5 м или давно стоит - ``None``."""
        with self._lock:
            pose = self._pose
            points = list(self._points)
            moved_at = self._moved_at
        if pose is None or moved_at is None or self._clock() - moved_at > TRAIL_FRESH_S:
            return None
        point = fg.trail_point(points, (pose[0], pose[1]))
        if point is None:
            return None
        return fg.wrap(math.atan2(point[1] - pose[1], point[0] - pose[0]) - pose[2])


class _Look(NamedTuple):
    """Что увидел лидар: поворот к людям (рад, ``None`` - людей не видно), данные исхода, счёт словами."""

    relative: Optional[float]
    data: Dict[str, Any]
    words: str


def _options(expected: Any, turn: Any) -> Tuple[bool, Optional[int]]:
    """Аргументы модели: поворачиваться ли (всё, кроме явного «нет») и сколько людей ждём (целое больше нуля)."""
    turning = turn is not False and str(turn).lower() not in ("false", "0", "нет")
    number = isinstance(expected, (int, float)) and not isinstance(expected, bool)
    wanted = int(expected) if number and expected > 0 else None
    return turning, wanted


class FaceGroupTool(MCPTool):
    """Повернуться на месте к людям рядом (к группе гостей) или посчитать их, не поворачиваясь.

    Поворот - как у ``move_direction`` (#6137): замки ``twist_mux``, снятие идущей поездки, действие ``spin``. Части
    собраны здесь, а не наследованием: тесты соседних тулов подменяют модуль ``navigation`` заглушкой, и класс от его
    ``MoveDirectionTool`` не собрался бы. Свойства каталога - литералами в теле класса (генератор читает исходник).
    """

    #: Как у ``move_direction`` (его поворот - тоже ``spin``): тул движения снимает идущую поездку, учёт владельца
    #: движения (``motion_owner``) узнаёт такие тулы по этому источнику.
    event_source = "action:/navigate_to_pose"

    def __init__(self, node, pose_source=None, sensors: Any = None, map_listener: Any = None, trail: Any = None):
        super().__init__(node)
        from action_msgs.srv import CancelGoal  # noqa: PLC0415 - ROS-типы только в рантайме ноды

        self.twist_locks = nav_tools.twist_mux_locks(node)
        self.controller_halt = nav_tools.ControllerHalt(node)
        self.behaviors = nb.BehaviorRunner(node)
        self.nav_cancel_client = node.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal")
        self._pose_source = pose_source if pose_source is not None else MapPoseSource(lambda: OnDemandTf(node))
        self._sensors = sensors if sensors is not None else approach_tools.RosSensors(node)
        self._map = map_listener if map_listener is not None else MapListener(node)
        self._trail = trail if trail is not None else OdomTrail(node)

    @property
    def name(self) -> str:
        return "face_group"

    @property
    def llm_visible(self) -> bool:
        # Ядро знает тул с 0.7.169 (#6270): класс действия, владелец, фразы исхода, срез экскурсии и хода остановки
        return True

    @property
    def description(self) -> str:
        return (
            "Повернуться на месте к людям рядом - к группе гостей, что шла следом, к собеседникам сзади или сбоку: "
            "робот находит людей лидаром и разворачивается к тем, кто у его следа (иначе к самой большой группе "
            "по направлению); людей не видно - разворот на 180°. Звать после приезда к месту "
            "экскурсии. expected - сколько людей ждём (тогда к ближайшим из группы). turn=false - только посчитать "
            "людей вокруг, не поворачиваясь."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="expected",
                type="integer",
                description="Сколько людей ждём рядом (необязательно): повернуться к стольким ближайшим.",
                required=False,
                minimum=1,
                maximum=10,
            ),
            MCPToolParameter(
                name="turn",
                type="boolean",
                description="Поворачиваться (по умолчанию да); false - только посчитать людей вокруг.",
                required=False,
                default=True,
            ),
        ]

    @property
    def slice(self) -> str:
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.LONG

    def execute(self, expected: Optional[int] = None, turn: Any = True) -> MCPToolResult:
        turning, wanted = _options(expected, turn)
        if turning:
            refusal = nav_tools._lock_refusal(self, "Поворот к людям не начат")
            if refusal is not None:
                return refusal
        pose = self._pose_source()
        if not pose.ok:
            return nav_tools._pose_failure(pose, "Не повернулся: не знаю, где стою на карте")
        look = self._look((pose.x, pose.y), pose.theta or 0.0, wanted)
        if not turning:
            return MCPToolResult(success=True, message=f"Рядом {look.words}", data=look.data)
        return self._turn(look)

    def _look(self, robot: fg.Vec2, yaw: float, wanted: Optional[int]) -> "_Look":
        """Люди вокруг, группа у следа, куда к ней повернуться (``None`` - не видно) и данные исхода."""
        found = self._people(robot, yaw)
        seen = found or []
        trail = self._trail_relative()
        trail_abs = None if trail is None else fg.wrap(yaw + trail)
        group = fg.choose(seen, trail_abs)
        relative = fg.facing(seen, yaw, wanted, trail_abs)
        data: Dict[str, Any] = {
            PEOPLE_FIELD: len(seen),
            "expected": wanted,
            SOURCE_FIELD: SOURCE_LIDAR if relative is not None else SOURCE_DEFAULT,
            "lidar": found is not None,
            "people_deg": _degrees(seen, yaw),
            "people_m": [round(person.distance, 2) for person in seen],
            "group": len(group),
            "group_deg": _degrees(group, yaw),
            "trail_deg": None if trail is None else round(math.degrees(trail)),
        }
        return _Look(relative, data, self._count_words(len(seen), len(group), wanted))

    def _trail_relative(self) -> Optional[float]:
        trail = getattr(self, "_trail", None)
        return trail.relative() if trail is not None else None

    def _turn(self, look: "_Look") -> MCPToolResult:
        """Повернуться к людям действием ``spin``; не видно - на 180°, уже смотрим - на месте."""
        relative = math.pi if look.relative is None else look.relative
        data = {**look.data, nav_tools.MOVE_KIND_FIELD: nav_tools.MOVE_KIND_TURN}
        if abs(relative) < FACING_TOLERANCE_RAD:
            data["turned_deg"] = 0
            return MCPToolResult(success=True, message=f"Уже смотрю на людей: {look.words}", data=data)
        # #7025: пока искали людей, вызов могли кончить («стой», новая команда) - тогда не поворачиваемся.
        refused = nb.ended_refusal(CALLS.claim(), self.node.get_logger(), behavior=nb.SPIN_ACTION)
        if refused is not None:
            refused.data = {**data, **(refused.data or {})}
            return refused
        self._clear_navigation()
        result = self.behaviors.spin(relative)
        turned = round(math.degrees(relative))
        result.data = {**(result.data or {}), **data, "turned_deg": turned}
        if result.success:
            side = "налево" if relative > 0 else "направо"
            lidar = look.relative is not None
            result.message = (
                f"Повернулся к людям {side} на {abs(turned)}°: {look.words}"
                if lidar
                else "Развернулся: людей рядом лидар не видит"
            )
            self.log_info(f"#6270 face_group: {result.message}")
        elif result.data.get("blocked"):
            # Тесно развернуться (стенд 19.12.2026 09:10Z: после подъезда к человеку у двери) - счёт всё равно нужен.
            result.message = f"Не повернулся к людям: тесно, в развороте препятствие; {look.words}"
        return result

    def _clear_navigation(self) -> None:
        """Снять идущую поездку перед поворотом: контроллер и behavior_server не должны вести робота разом."""
        client = getattr(self, "nav_cancel_client", None)
        if client is None:
            return
        call, response = nav_tools._cancel_all_goals(
            client, nav_tools._CANCEL_ALL_LABEL, nav_tools._CANCEL_ALL_TIMEOUT_SEC
        )
        if call.success and classify_cancel_response(response).kind == CANCEL_CONFIRMED:
            self.log_warning("#6270 face_group: шла поездка - снял её перед поворотом")
            self.controller_halt("face_group", rounds=1)

    def _people(self, robot: fg.Vec2, yaw: float) -> Optional[List[fg.Person]]:
        """Люди по лидару; ``None`` - нечем смотреть (нет скана, TF или карты)."""
        scan = self._sensors.scan(approach_tools.SCAN_WAIT_S)
        if scan is None:
            self.log_warning("#6270 face_group: скана нет")
            return None
        laser = self._sensors.transforms(BASE_FRAME, (scan.frame_id,)).get(scan.frame_id)
        grid = self._map.latest(MAP_WAIT_S)
        if laser is None or grid is None:
            self.log_warning(f"#6270 face_group: нет {'TF лидара' if laser is None else 'карты ' + MAP_TOPIC}")
            return None
        return fg.people(scan_points_in_map(scan, laser, robot, yaw), grid, robot)

    @staticmethod
    def _count_words(count: int, group: int, expected: Optional[int]) -> str:
        """Счёт словами: первыми - к кому поворачиваемся (группа), посторонние - отдельно.

        Стенд 19.12.2026 11:06Z (экскурсия vector3): «вижу 2, в группе 1 из 2» модель прочла как «оба на месте».
        """
        if not count and expected is None:
            return "никого не вижу"
        words = f"вижу {group} из {expected}" if expected is not None else f"вижу {group}"
        others = count - group
        return f"{words} и ещё {others} в стороне" if others else words


def _degrees(people: List[fg.Person], yaw: float) -> List[int]:
    """Направления на людей относительно курса робота, градусы (плюс - слева)."""
    return [round(math.degrees(fg.wrap(person.bearing - yaw))) for person in people]
