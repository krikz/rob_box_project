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
"""

from __future__ import annotations

import math
import threading
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose

from rob_box_dialog import knowledge as kn

from .. import waypoint_names
from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from ..core import approach as ap
from ..localization_watch import LocalizationWatch
from ..map_pose import BASE_FRAME, MapPose, MapPoseSource, OnDemandTf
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

# Виды отказа до поездки (поле ``outcome`` данных; фразы ядра - по ним).
APPROACH_NO_PERSON = "no_person_in_view"
APPROACH_NOT_IN_VIEW = "person_not_in_view"
APPROACH_UNKNOWN_NAME = "person_unknown"
APPROACH_PEOPLE_UNAVAILABLE = "people_unavailable"
APPROACH_VISION_SILENT = "vision_silent"
APPROACH_NO_RANGE = "range_unknown"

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


# ============================================================
# Сообщения ROS -> core.approach
# ============================================================


def _point(point: Any, status: str) -> Optional[ap.Vec3]:
    """Точка наблюдения в кадре со статусом ``ok``; иначе (или NaN) - ``None``."""
    if status != "ok" or point is None:
        return None
    values = (float(point.x), float(point.y), float(point.z))
    return values if all(math.isfinite(v) for v in values) else None


def sighting_from_message(message: Any) -> ap.Sighting:
    """``Observation`` -> :class:`core.approach.Sighting`."""
    header = message.header
    return ap.Sighting(
        class_name=str(message.class_name),
        source=str(message.source),
        stamp=float(header.stamp.sec) + float(header.stamp.nanosec) * 1e-9,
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


# ============================================================
# ApproachPersonTool
# ============================================================


class ApproachPersonTool(MCPTool):
    """Подъехать к человеку в кадре передней камеры и встать к нему лицом."""

    event_source = "action:/navigate_to_pose"
    #: Сторож локализации, замки руля и сторож чужих целей - как у поездки по координатам; ставит ``__init__``.
    localization_watch: Optional[LocalizationWatch] = None

    def __init__(
        self,
        node: Any,
        pose_source: Optional[Callable[[], MapPose]] = None,
        people_call: Optional[people_tools.PeopleCall] = None,
        sensors: Optional[RosSensors] = None,
    ) -> None:
        super().__init__(node)
        self.nav_client = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self.controller_halt = ControllerHalt(node)
        self.localization_watch = LocalizationWatch(node)
        self.twist_locks = twist_mux_locks(node)
        self.goal_watch = nav_goal_watch(node)
        self._pose_source = pose_source if pose_source is not None else MapPoseSource(lambda: OnDemandTf(node))
        self._people = people_call if people_call is not None else people_tools.ros_people_call(node)
        self._sensors = sensors if sensors is not None else RosSensors(node)

    @property
    def name(self) -> str:
        return "approach_person"

    @property
    def description(self) -> str:
        return (
            "Подъехать к человеку, которого робот видит передней камерой, и встать к нему лицом. "
            "Звать на «подъедь ко мне», «подъезжай к человеку», «подойди к Маше». "
            "name - имя или кличка знакомого человека; «ко мне», «к человеку», «к нему» - без имени: тогда ближайший "
            "в кадре. "
            "Человека не видно - тул так и скажет, сам не ищет."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="name",
                type="string",
                description="Имя или кличка знакомого человека, как его назвали. Пусто - ближайший человек в кадре.",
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
    def llm_visible(self) -> bool:
        # Пока ядро диалога не знает тул (класс действия, группа навигации, фразы исхода), модели его не показываем
        # и на сервере не регистрируем: тул вне ``TOOL_CLASSES`` валидатор команды всё равно не исполнит, а каталог
        # пакета ядра его не содержит. Включит PR с пином ядра, где тул уже есть: ``llm_visible`` True, скилл
        # navigation (tools/gen_tool_catalog.py), регистрация в ``mcp_server`` с ``self.map_pose_source``.
        return False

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
        sighting, person_name, sightings = found
        located = self._locate(sighting, target, sightings)
        if isinstance(located, MCPToolResult):
            return located
        pose, person, source = located
        plan = ap.plan_approach((pose.x, pose.y), pose.theta or 0.0, person, stop_m)
        fields = {
            "name": person_name,
            "person_id": sighting.candidate_id[:8] or None,
            "class_name": sighting.class_name,
            "position_source": source,
            "person": {"x": round(person[0], 3), "y": round(person[1], 3), "frame_id": pose.frame_id},
            "distance_before_m": round(plan.distance_m, 3),
            "travel_m": round(plan.travel_m, 3),
            "stop_distance_m": stop_m,
            "turn_only": plan.turn_only,
        }
        return self._drive(plan, pose.frame_id, target, fields)

    def _find(self, said: str, target: str):
        """Кого объезжать: ``(наблюдение, имя записи лица или None, все наблюдения окна)`` или отказ."""
        ids, person_name = None, None
        if said:
            named = self._ids_for(said)
            if isinstance(named, MCPToolResult):
                return named
            person_name, ids = named
        sightings, heard = self._sensors.observations(LOOK_S)
        sighting = ap.pick_target(sightings, ids)
        if sighting is not None:
            return sighting, person_name, sightings
        if not heard:
            return _failure(APPROACH_VISION_SILENT, target)
        seen = sorted({s.class_name for s in sightings})
        return _failure(APPROACH_NOT_IN_VIEW if said else APPROACH_NO_PERSON, target, name=person_name, seen=seen)

    def _ids_for(self, said: str):
        """Имя -> ``(имя записи, id записей лиц с ним)`` по списку службы лиц или отказ.

        Сначала имена, потом клички (``epithet``): лицо без имени робот называет кличкой («Седой усач»), и так же его
        может назвать человек или ТАРС.
        """
        ok, reason, data = self._people(people_tools.OP_LIST, "all", "", "")
        if not ok:
            return _failure(APPROACH_PEOPLE_UNAVAILABLE, said, owner_reason=reason or people_tools.OWNER_UNAVAILABLE)
        rows = [row for row in (data or {}).get("people", []) if row.get("id")]
        candidates: List[str] = []
        for field in ("name", "epithet"):
            labels = sorted({str(row[field]) for row in rows if row.get(field)})
            match = waypoint_names.resolve(said, labels)
            if match.name is not None:
                return match.name, [str(row["id"]) for row in rows if row.get(field) == match.name]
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

    def _drive(self, plan: ap.ApproachPlan, frame_id: str, target: str, fields: Dict[str, Any]) -> MCPToolResult:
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
            timeout=APPROACH_TRIP_TIMEOUT_S,
            halt=self.controller_halt,
            localization=self.localization_watch,
            watch=getattr(self, "goal_watch", None),
        )
        goal = {"x": round(plan.goal[0], 3), "y": round(plan.goal[1], 3), "theta": round(plan.heading, 3)}
        _with_target(result, target, goal=goal, **fields)
        if result.success:
            result.message = _arrival_message(plan.turn_only, fields.get("name"))
            self.log_info(f"✅ Подъезд ({target}) завершён: {result.data.get(kn.NAV_ARRIVAL_FIELD)}")
        return result


def _arrival_message(turn_only: bool, person_name: Optional[str]) -> str:
    """Подсказка модели по успеху: доехал или только повернулся, и к кому."""
    verb = "Повернулся" if turn_only else "Подъехал"
    return f"{verb}: {person_name} передо мной" if person_name else f"{verb} к человеку"
