#!/usr/bin/env python3
"""patrol.py - тул ``patrol``: «обойди дом, проверь окна и свет».

Объезжает точки карты, на каждой оглядывается кругом и возвращается, откуда начал. Снимки смотрит узел на Vision
(``rob_box_perception.room_look``): на просьбу он сразу отвечает «снял» - и робот поворачивается дальше, а что на снимке, говорит
вторым ответом, секунд через шесть. Доклад строит ``core.patrol``, снимки находок уходят хозяину в Telegram - и когда обход прервали.
Заодно зрение перечисляет, что где лежит: это - в журнал вещей, для «где мой рюкзак?» (``map_items``).
"""

from __future__ import annotations

import json
import sqlite3
import threading
import time
import uuid
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any, Callable, Dict, List, Optional, Tuple

from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient

from rob_box_dialog import knowledge as kn

from .. import waypoint_names
from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from ..core import patrol
from ..core.action_outcome import NAV_ABORTED, NAV_SUCCEEDED, NAV_TIMEOUT, trip_ceiling_s
from ..localization_watch import LocalizationWatch
from ..map_pose import MapPose
from ..things_store import ThingsStore
from .camera_photo import OWNER
from .navigation import (
    ControllerHalt,
    _lock_refusal,
    _pose_failure,
    _send_nav_goal,
    nav_goal_watch,
    twist_mux_locks,
)
from .observe import REASON_NO_ANSWER, ResultBox, listener, sender

if TYPE_CHECKING:
    from ..waypoint_adapter import WaypointAdapter

#: Темы и второй ответ - контракт с ``rob_box_perception.room_look``.
REQUEST_TOPIC = "/perception/room/request"
RESULT_TOPIC = "/perception/room/result"
ANSWER_SUFFIX = "/answer"
#: ``DialogOutput.kind``: снимок по id наблюдения - берёт и отправляет бот (``rob_box_telegram.observe_video``).
PHOTO_KIND = "video"

#: Сколько ждать «снял», с: первый кадр (до 5), выбор резкого (1), сеть между платами.
SHOT_WAIT_S = 12.0
#: Сколько ждать модель после последнего снимка, с: две попытки по 20.
ANSWERS_WAIT_S = 45.0
TURN_TIMEOUT_S = 20.0
#: Осталось меньше - к следующему месту не едем, с: дорога, круг и путь назад.
MIN_ROOM_S = 150.0

#: Почему не поехал или не смотрит - словами для человека; причина - в данных.
BLIND = {
    "camera_silent": "камера молчит",
    "vlm_unavailable": "визуальная модель не настроена",
    "busy": "камера занята наблюдением",
    "privacy_mode": "в режиме приватности кадры в облако не уходят",
    REASON_NO_ANSWER: "зрение не ответило",
}
BLIND_OTHER = "зрение не работает"
#: Место не достать - едем к следующему; остальное (стоп, руль, потеря карты) - конец обхода, как у ``find_person``.
SKIP_OUTCOMES = (NAV_ABORTED, NAV_TIMEOUT)

Pose = Tuple[float, float, float]


@dataclass
class _Walk:
    """Ход обхода."""

    #: Откуда робот начал: сюда и вернётся.
    start: MapPose
    #: Когда он должен вернуться, по часам ``monotonic``.
    deadline: float
    #: Снимки, о которых зрение ещё не ответило: ``(место, номер ответа, его событие)``.
    waiting: List[Tuple[patrol.Room, str, threading.Event]] = field(default_factory=list)

    @property
    def left(self) -> float:
        return self.deadline - time.monotonic()


class PatrolTool(MCPTool):
    """Обойти точки карты, осмотреться на каждой и доложить."""

    event_source = "action:/navigate_to_pose"

    def __init__(
        self,
        node: Any,
        waypoint_store: "WaypointAdapter",
        pose_source: Callable[[], MapPose],
        post: Callable[..., None],
        things: ThingsStore,
        publish: Optional[Callable[[Dict[str, Any]], None]] = None,
    ) -> None:
        super().__init__(node)
        self.nav_client = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self.controller_halt = ControllerHalt(node)
        self.localization_watch = LocalizationWatch(node)
        self.twist_locks = twist_mux_locks(node)
        self.goal_watch = nav_goal_watch(node)
        self._waypoints = waypoint_store
        #: Сказали ли уже, что пола с этой камеры не видно: каждый вечер слушать одно и то же ни к чему.
        self._floor_told = False
        self._pose_source = pose_source
        self._post = post
        self._things = things
        self._box = ResultBox()
        self._publish = publish if publish is not None else self._ros_channel(node)

    def _ros_channel(self, node: Any) -> Callable[[Dict[str, Any]], None]:
        """Издатель запроса и подписка на ответы - постоянные, как у ``observe``."""
        from std_msgs.msg import String  # noqa: PLC0415 - ROS-типы только в рантайме ноды

        node.create_subscription(String, RESULT_TOPIC, listener(self._box), 10)
        return sender(node.create_publisher(String, REQUEST_TOPIC, 10))

    @property
    def name(self) -> str:
        return "patrol"

    @property
    def description(self) -> str:
        return (
            "Обойти комнаты и проверить, всё ли в порядке: закрыты ли окна, горит ли свет, нет ли воды на полу. Звать на «обойди "
            "дом», «сделай обход», «проверь окна», «дома всё в порядке?» - и про одну комнату, если ты не там (places): «выключен ли "
            "свет на кухне?», «съезди на кухню, закрыто ли там окно». Сам доезжает, в каждой комнате оглядывается кругом и "
            "возвращается - поездок к нему не добавляй. Доклад говорит код, снимки находок уходят хозяину в Telegram. Идёт минуты. "
            "Заодно запоминает, что где лежит: «посмотри и запомни, где что лежит» - тоже сюда, а «где мой рюкзак?» - map_items. "
            "О том, что прямо перед тобой, - observe; найти человека - find_person."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="places",
                type="string",
                description="Какие точки проверить, через запятую: «кухня, спальня». Пусто - все.",
                required=False,
                default="",
            ),
        ]

    @property
    def slice(self) -> str:
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.LONG

    def execute(self, places: str = "") -> MCPToolResult:
        deadline = time.monotonic() + trip_ceiling_s() - ANSWERS_WAIT_S
        refusal = _lock_refusal(self, "Обход не начат")
        if refusal is not None:
            return refusal
        pose = self._pose_source()
        if not pose.ok:
            return _pose_failure(pose, "Не пошёл в обход: не знаю, где стою на карте")
        points, unknown = self._points(places, pose)
        if unknown:
            return _refused(kn.NAV_UNKNOWN_TARGET, f"Не знаю такой точки: {', '.join(unknown)}")
        walk = _Walk(pose, deadline)
        blind = self._shoot(patrol.Room(patrol.HERE), walk)  # до дороги: вслепую обходить незачем
        if blind:
            return _refused(blind, f"Не пошёл в обход: {BLIND.get(blind, BLIND_OTHER)}")
        self.log_info(f"🚶 обход: {', '.join(point['name'] for point in points)}")
        rooms, failed = self._visit_all(points, walk)
        self._hear(walk)
        self._remember(rooms)
        for photo, caption in (found for room in rooms for found in room.photos()):
            self._post(OWNER, json.dumps({"id": photo, "caption": caption}, ensure_ascii=False), PHOTO_KIND)
        return self._told(rooms, failed)

    def _points(self, places: str, pose: MapPose) -> Tuple[List[Dict[str, Any]], List[str]]:
        """Точки в порядке объезда и имена, которых на карте нет. Карта без точек - место, где робот стоит."""
        known = {point["name"]: point for point in self._waypoints.list_waypoints()}
        asked = [name.strip() for name in (places or "").split(",") if name.strip()]
        if not asked and not known:
            return [{"name": patrol.HERE, "x": pose.x, "y": pose.y, "theta": pose.theta or 0.0}], []
        matches = {name: waypoint_names.resolve(name, list(known)).name for name in asked}
        unknown = [name for name, match in matches.items() if match is None]
        chosen = [known[name] for name in (dict.fromkeys(filter(None, matches.values())) if asked else known)]
        return patrol.route(chosen, (pose.x, pose.y)), unknown

    def _visit_all(self, points: List[Dict[str, Any]], walk: _Walk) -> Tuple[List[patrol.Room], Optional[MCPToolResult]]:
        """Объехать точки и вернуться: места, до которых дошла очередь, и чем обход прервали (``None`` - не прервали)."""
        rooms: List[patrol.Room] = []
        for point in points:
            room = patrol.Room(point["name"])
            rooms.append(room)
            if walk.left < MIN_ROOM_S:
                room.missed = patrol.NO_TIME
                continue
            failed = self._visit(point, room, walk)
            if failed is not None:
                return rooms, failed
        if rooms[0].name != patrol.HERE:
            self._drive((walk.start.x, walk.start.y, walk.start.theta or 0.0), walk)
        return rooms, None

    def _visit(self, point: Dict[str, Any], room: patrol.Room, walk: _Walk) -> Optional[MCPToolResult]:
        """Доехать и оглядеться. ``None`` - обходим дальше; иначе - чем обход кончился."""
        place = (point["x"], point["y"], point["theta"])
        failed = None if room.name == patrol.HERE else self._drive(place, walk)
        if failed is not None:
            room.missed = patrol.NOT_REACHED
            return None if _outcome(failed) in SKIP_OUTCOMES else failed
        for index, heading in enumerate(patrol.headings(point["theta"])):
            failed = self._turn(heading, place, walk) if index else None
            if failed is None:
                self._shoot(room, walk)
            elif _outcome(failed) not in SKIP_OUTCOMES:
                return failed
        return None

    def _shoot(self, room: patrol.Room, walk: _Walk) -> str:
        """Снимок этой стороны; что на нём, зрение скажет позже (``walk.waiting``). Не снял - причина."""
        request_id = f"room-{uuid.uuid4().hex[:12]}"
        answer_id = request_id + ANSWER_SUFFIX
        shot, answer = self._box.expect(request_id), self._box.expect(answer_id)
        self._publish({"request_id": request_id, "who": f"обход {room.name}"})
        shot.wait(SHOT_WAIT_S)
        taken = self._box.take(request_id) or {"reason": REASON_NO_ANSWER}
        if taken.get("ok"):
            walk.waiting.append((room, answer_id, answer))
            return ""
        self._box.take(answer_id)
        reason = str(taken.get("reason") or "error")
        self.log_warning(f"🚶 {room.name}: снимка нет - {reason}")
        return reason

    def _hear(self, walk: _Walk) -> None:
        """Дождаться ответов о снимках. Не пришёл или отказ - этого взгляда не было."""
        until = time.monotonic() + ANSWERS_WAIT_S
        for room, answer_id, answer in walk.waiting:
            answer.wait(max(0.0, until - time.monotonic()))
            said = self._box.take(answer_id) or {"reason": REASON_NO_ANSWER}
            photo = str(said.get("id") or "")
            room.things.extend({**thing, "photo": photo} for thing in said.get("things") or ())
            if said.get("ok"):
                room.looks.append((said.get("answers") or {}, photo))
            else:
                self.log_warning(f"🚶 {room.name}: снимок не разобран - {said.get('reason')}")

    def _remember(self, rooms: List[patrol.Room]) -> None:
        """Что где лежит - в журнал вещей."""
        try:
            for room in rooms:
                self._things.add(room.name, room.things)
        except sqlite3.Error as error:
            self.log_warning(f"🚶 что где лежит, не записал: {error}")

    def _drive(self, target: Pose, walk: _Walk) -> Optional[MCPToolResult]:
        return self._goal(target, walk, ceiling=max(1.0, walk.left))

    def _turn(self, heading: float, place: Pose, walk: _Walk) -> Optional[MCPToolResult]:
        """Повернуться там, где робот встал: от точки до него - допуск Nav2."""
        pose = self._pose_source()
        x, y = (pose.x, pose.y) if pose.ok else place[:2]
        return self._goal((x, y, heading), walk, timeout=TURN_TIMEOUT_S)

    def _goal(self, target: Pose, walk: _Walk, **term: float) -> Optional[MCPToolResult]:
        """Цель Nav2 тем же путём, что поездка к точке: ``None`` - доехал, иначе исход."""
        result = _send_nav_goal(
            self.nav_client,
            self.node,
            *target,
            frame_id=walk.start.frame_id,
            halt=self.controller_halt,
            localization=self.localization_watch,
            watch=self.goal_watch,
            **term,
        )
        return None if result.success else result

    def _told(self, rooms: List[patrol.Room], failed: Optional[MCPToolResult]) -> MCPToolResult:
        """Доклад; обход прервали - и чем."""
        told, floor_seen = patrol.report(rooms), patrol.floor_seen(rooms)
        if not floor_seen and not self._floor_told:
            told, self._floor_told = f"{told} {patrol.FLOOR_UNSEEN}", True
        self.log_info(f"🚶 обход кончен: {told}")
        seen = [{"name": room.name, "seen": room.words(), "looks": len(room.looks)} for room in rooms]
        if failed is None:
            data = {kn.NAV_OUTCOME_FIELD: NAV_SUCCEEDED, "rooms": seen, "floor_seen": floor_seen, "summary": told}
            return MCPToolResult(success=True, message=told, data=data)
        data = {**(failed.data or {}), "rooms": seen, "floor_seen": floor_seen, "summary": f"Обход прервал. {told}"}
        return MCPToolResult(success=False, error=failed.error, message=data["summary"], data=data)


def _outcome(result: MCPToolResult) -> Any:
    """Исход Nav2 в данных неуспешной поездки (``None`` - не сказан)."""
    return (result.data or {}).get(kn.NAV_OUTCOME_FIELD)


def _refused(reason: str, message: str) -> MCPToolResult:
    data = {kn.NAV_OUTCOME_FIELD: reason, "reason": reason, "summary": f"{message}."}
    return MCPToolResult(success=False, error=reason, message=message, data=data)
