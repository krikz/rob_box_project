#!/usr/bin/env python3
"""follow.py - тул ``follow_person``: ехать за человеком, пока не скажут «стой» или он не пропадёт (#6036).

Слово владельца 16.12.2026: «фичу фоллоу - если человек возьмёт жёлтый мяч и пойдёт, чтобы робот ехал за ним, ну или за
человеком целиком»; 17:14Z: «не только за мячом, за объектом в общем». Здесь - человек; предметы - тул
``follow_object`` (#6074, ``tools/follow_object.py``) на той же машине слежения.

Как едет. Кого и где - как подъезд (``tools.approach``: имя или ближайший, глубина, а без неё бокс + лидар). Дальше одна
цель ``NavigateToPose`` с деревом ``follow_person.xml`` (``docker/main/config/nav2/behavior_trees``): путь к свежей цели
2 раза в секунду, ``FollowPath`` без конца. Тул 4 раза в секунду находит человека в новых кадрах (``core.follow``)
и шлёт цель в тему ``goal_update`` (``GoalUpdater`` Nav2): точка за дистанцию до человека, курсом на него; по прямой
мешает стена - точка на его следе. Скрылся за углом - робот едет туда, где его видел, и осматривается (#7023).

Где он в кадре. Кадр приходит позже, чем снят, а робот в это время поворачивается: точка считается по скану и
позе на момент кадра (``FollowFeed.scan_at``, ``pose_at``). Без глубины дальность - до него самого
(``core.box_range``), а не до ближайшего предмета в его боксе, как у подъезда (#7023).

Он ли это. По дороге, а если зрение говорит, во что люди одеты (``/perception/people_looks``, #7610), - и по одежде.
Слушать это тул начинает раньше, чем искать человека: к старту робот его уже запомнил.

Конец:
* «стой» / ``stop_navigation`` / кнопка - цель снята (CANCELED) - исход ``stopped``, успех;
* человека не видно, а робот доехал и не нашёл его (``core.follow.lost``) - цель снимает тул, контроллер гасится -
  исход ``follow_lost``;
* робот стоит вдали от цели (``core.follow.no_way``: пути к ней нет) - так же, исход Nav2 ``aborted``;
* срок :data:`FOLLOW_MAX_S` - так же, исход ``timeout``;
* Nav2 отказал (путь перекрыт) - исход Nav2;
* цель сняла следующая команда (поездка, поворот, шаг) - исход ``preempted``, молча.

Своё дерево у цели - и правило Nav2 о вытеснении (#6302, C5): цель с другим деревом идущую не вытесняет, а получает
ABORTED. Поэтому перед целью слежения идущая поездка снимается (``navigation._switch_tree``), а поездка, которую звали
во время слежения, так же снимает слежение - тогда его исход ``preempted``, а не «остановился».

Подписки (кадры зрения, лидар) и слушатель TF живут только пока едем (:class:`FollowFeed`).
"""

from __future__ import annotations

import collections
import math
import threading
import time
from typing import Any, Callable, Deque, Dict, List, Optional, Tuple

from rob_box_dialog import knowledge as kn
from rob_box_nav_common import people_looks

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType, shared_publisher, wait_future
from ..core import action_outcome as ao
from ..core import approach as ap
from ..core import box_range
from ..core import follow as fl
from ..core.follow_journal import FollowJournal
from ..core.sight_queue import SightQueue
from ..map_pose import BASE_FRAME, MAP_FRAME, MapPose, POSE_STATUS_OK, OnDemandTf
from ..motion_calls import CALLS
from . import approach as approach_tools
from .navigation import _GOAL_LEDGER, _nav_failure, _preempted_by, _switch_tree, _with_target

#: Тема ``GoalUpdater`` (``goal_updater_topic`` bt_navigator, по умолчанию ``goal_update``).
GOAL_UPDATE_TOPIC = "/goal_update"
#: Дерево слежения внутри контейнера nav2 (``./config:/config`` в ``docker/main/docker-compose.yaml``).
FOLLOW_TREE = "/config/nav2/behavior_trees/follow_person.xml"
#: Как часто тул ищет человека в новых кадрах и обновляет цель, с.
UPDATE_PERIOD_S = 0.25
#: Дольше за человеком не едем без новой команды, с.
FOLLOW_MAX_S = 600.0
#: Сколько ждать позу робота у слушателя TF слежения на шаге, с.
POSE_WAIT_S = 0.2
#: Сколько ждать приёма цели Nav2, с (как у поездки: ``navigation._GOAL_ACCEPT_TIMEOUT_SEC``).
GOAL_ACCEPT_TIMEOUT_S = 10.0
#: Скан лидара старше - не скан, с (лидар шлёт 10 в секунду).
SCAN_MAX_AGE_S = 1.0
#: Сколько последних сканов помнить: кадр зрения приходит позже своего скана (:meth:`FollowFeed.scan_at`).
SCAN_DEPTH = 30
#: Скан дальше от кадра по штампам - не его момент, с: часы датчиков разошлись, берётся последний.
SCAN_MATCH_S = 0.3
#: Как часто смотреть, пришёл ли первый скан, с: подписка на лидар появляется вместе со слежением.
SCAN_POLL_S = 0.05

# Исходы слежения (поле ``outcome``) - контракт с ядром диалога: фразы исхода строит ядро по ним
# (``kn.FOLLOW_TOOL_PHRASES``, rob_box_dialog_core 0.7.105), значения берутся оттуда. Отказы до старта - те же,
# что у подъезда (``kn.APPROACH_*``).
FOLLOW_STOPPED = kn.FOLLOW_STOPPED
FOLLOW_LOST = kn.FOLLOW_LOST
FOLLOW_TIMEOUT = kn.FOLLOW_TIMEOUT

#: ``исход -> (ошибка для журнала, подсказка модели)``.
FOLLOW_MESSAGES: Dict[str, Tuple[str, str]] = {
    FOLLOW_STOPPED: ("", "Остановился, больше не еду за {target}"),
    FOLLOW_LOST: ("Человек пропал из кадра дольше {lost:.1f} с", "Потерял из виду: {target}"),
    FOLLOW_TIMEOUT: ("Слежение дольше {limit:.0f} с", "Еду за {target} слишком долго - остановился"),
}


def _follow_result(kind: str, target: str, **data: Any) -> MCPToolResult:
    error, message = FOLLOW_MESSAGES[kind]
    fields = {kn.NAV_OUTCOME_FIELD: kind, kn.NAV_TARGET_FIELD: target, **data}
    if kind != FOLLOW_STOPPED:
        fields["reason"] = kind
    return MCPToolResult(
        success=kind == FOLLOW_STOPPED,
        error=error.format(lost=fl.LOST_S, limit=FOLLOW_MAX_S) or None,
        message=message.format(target=target),
        data=fields,
    )


# ============================================================
# Подписки на время слежения
# ============================================================


class FollowFeed:
    """Кадры зрения, лидар и слушатель TF - пока едем за человеком; ``close`` снимает всё. ``looks`` - слушать и то, во
    что люди одеты: зрение считает это, только пока его слушают."""

    def __init__(self, node: Any, looks: bool = True) -> None:
        from rclpy.qos import qos_profile_sensor_data  # noqa: PLC0415 - лениво: модуль импортируется в CI без ROS
        from rob_box_perception_msgs.msg import Observation  # noqa: PLC0415
        from sensor_msgs.msg import LaserScan  # noqa: PLC0415
        from std_msgs.msg import String  # noqa: PLC0415

        self._node = node
        self._lock = threading.Lock()
        self._seen = SightQueue()
        self._scans: Deque[ap.Scan] = collections.deque(maxlen=SCAN_DEPTH)
        self._scan_came = -math.inf
        self._static: Dict[str, Any] = {}
        #: Сколько пришло и сколько обратных вызовов упало - в данные исхода (почему потеряли человека).
        self.counts = collections.Counter(observations=0, looks=0, scans=0, callback_errors=0)
        self._tf = OnDemandTf(node)
        self._subscriptions = [
            node.create_subscription(Observation, approach_tools.OBSERVATIONS_TOPIC, self._on_observation,
                                     qos_profile_sensor_data),
            node.create_subscription(LaserScan, approach_tools.SCAN_TOPIC, self._on_scan, qos_profile_sensor_data),
        ]
        if looks:
            self._subscriptions.append(
                node.create_subscription(String, people_looks.TOPIC, self._on_looks, qos_profile_sensor_data)
            )

    def _on_observation(self, message: Any) -> None:
        # Исключение в обратном вызове поднялось бы в исполнитель и остановило бы узел (mcp_server ловит только
        # снятые на ходу подписки, #5631): кадр, который не разобрался, - строка в счётчике, а не падение сервера.
        try:
            sighting = approach_tools.sighting_from_message(message)
        except Exception:  # noqa: BLE001
            self.counts["callback_errors"] += 1
            return
        self._seen.put(sighting)
        self.counts["observations"] += 1

    def _on_looks(self, message: Any) -> None:
        looks = people_looks.parse(message.data)
        if looks is None:
            self.counts["callback_errors"] += 1
            return
        self._seen.put_looks(looks)
        self.counts["looks"] += 1

    def _on_scan(self, message: Any) -> None:
        try:
            scan = approach_tools.scan_from_message(message)
        except Exception:  # noqa: BLE001
            self.counts["callback_errors"] += 1
            return
        with self._lock:
            self._scans.append(scan)
            self._scan_came = time.monotonic()
            self.counts["scans"] += 1

    def drain(self) -> List[ap.Sighting]:
        """Кадры, пришедшие с прошлого вызова; люди - с видом, если зрение его считает."""
        return self._seen.take()

    def scan(self) -> Optional[ap.Scan]:
        """Последний скан, если он свежий (:data:`SCAN_MAX_AGE_S`)."""
        with self._lock:
            return self._scans[-1] if time.monotonic() - self._scan_came <= SCAN_MAX_AGE_S else None

    def scan_at(self, stamp: float) -> Optional[ap.Scan]:
        """Скан на момент кадра ``stamp`` - ближайший по штампу; на этот момент скана нет - последний.

        Кадр проходит детектор и приходит на 0.15-0.38 с позже скана, снятого вместе с ним (стенд 23.12.2026), а
        робот за это время поворачивается: с последним сканом бокс показывал бы мимо человека (#7023).
        """
        with self._lock:
            scans = list(self._scans)
        nearest = min(scans, key=lambda scan: abs(scan.stamp - stamp), default=None)
        if nearest is not None and abs(nearest.stamp - stamp) <= SCAN_MATCH_S:
            return nearest
        return self.scan()

    def robot_pose(self) -> MapPose:
        """Поза робота в карте сейчас; нет трансформа - отказ со статусом (как ``MapPoseSource``)."""
        return self._pose(lambda: self._tf.latest(MAP_FRAME, BASE_FRAME, POSE_WAIT_S))

    def pose_at(self, stamp: float) -> MapPose:
        """Поза робота в карте на момент ``stamp``; TF на этот момент (ещё) нет - отказ."""
        return self._pose(lambda: self._tf.at(MAP_FRAME, BASE_FRAME, stamp))

    def _pose(self, lookup: Callable[[], Any]) -> MapPose:
        try:
            transform = lookup()
        except Exception as exc:  # noqa: BLE001 - нет позы = шаг без цели, а не падение тула
            return MapPose("no_transform", MAP_FRAME, detail=str(exc))
        x, y, _z = transform.translation
        return MapPose(POSE_STATUS_OK, MAP_FRAME, x=float(x), y=float(y), theta=transform.yaw)

    def static(self, source: str) -> Optional[Any]:
        """Неподвижный трансформ база ← ``source`` (камера, лидар): запрашивается один раз."""
        if source not in self._static:
            try:
                self._static[source] = self._tf.latest(BASE_FRAME, source, approach_tools.TF_WAIT_S)
            except Exception:  # noqa: BLE001 - нет трансформа: без глубины точку не посчитать
                return None
        return self._static[source]

    def close(self) -> None:
        for subscription in self._subscriptions:
            self._node.destroy_subscription(subscription)
        self._subscriptions = []
        self._tf.close()


def _first_scan(feed: Any, clock: Callable[[], float], sleep: Callable[[float], None]) -> None:
    """Дождаться первого скана: подписка на лидар появляется вместе со слежением. Не пришёл - едем без него."""
    deadline = clock() + approach_tools.SCAN_WAIT_S
    while feed.scan() is None and clock() < deadline:
        sleep(SCAN_POLL_S)


def _pose_then(feed: Any, stamp: float, now: MapPose) -> MapPose:
    """Где робот был в момент ``stamp``; TF этого момента нет - где он сейчас (``now``)."""
    then = feed.pose_at(stamp)
    return then if then.ok else now


def _obstacles(feed: Any, now: MapPose) -> Optional[List[ap.Vec2]]:
    """Что видит лидар, в карте; ``None`` - нет свежего скана или места лидара на роботе."""
    scan = feed.scan()
    laser_tf = feed.static(scan.frame_id) if scan is not None else None
    if laser_tf is None:
        return None
    pose = _pose_then(feed, scan.stamp, now)
    return fl.obstacle_points(scan, laser_tf, (pose.x, pose.y), pose.theta or 0.0)


# ============================================================
# FollowPersonTool
# ============================================================


class FollowPersonTool(approach_tools.ApproachPersonTool, MCPTool):
    """Ехать за человеком, держа дистанцию, пока не скажут «стой» или он не пропадёт из кадра.

    Поиск человека и точка - от подъезда (наследование). ``MCPTool`` в базах и свойства каталога в теле класса -
    для генератора каталога (tools/gen_tool_catalog.py читает исходник, наследованное он не видит).
    """

    event_source = "action:/navigate_to_pose"
    #: Узнавать и по одежде (``follow_object`` едет не за человеком).
    by_clothes = True

    def __init__(self, node: Any, pose_source=None, people_call=None, sensors=None,
                 open_feed: Optional[Callable[[], Any]] = None, clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep) -> None:
        super().__init__(node, pose_source, people_call, sensors)
        self._open_feed = open_feed or (lambda: FollowFeed(node, looks=self.by_clothes))
        self._clock = clock
        self._sleep = sleep
        self._camera: Optional[ap.Intrinsics] = None

    @property
    def name(self) -> str:
        return "follow_person"

    @property
    def description(self) -> str:
        return (
            "Ехать за человеком, которого робот видит передней камерой, держа дистанцию, пока не скажут «стой» или "
            "человек не пропадёт из кадра. Звать на «за мной», «иди за мной», «езжай за Машей». name - имя или кличка "
            "знакомого в именительном падеже; «за мной» - без имени: ближайший в кадре."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="name",
                type="string",
                description=(
                    "Имя или кличка знакомого человека в именительном падеже. Пусто - ближайший человек в кадре."
                ),
                required=False,
                default="",
            ),
            # Числа - литералами: каталог тулов строится разбором исходника; равенство константам - тест #6036.
            MCPToolParameter(
                name="distance",
                type="number",
                description="На каком расстоянии держаться за человеком, м (по умолчанию 1.2).",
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
        target = said or approach_tools.PERSON_WORD
        stop_m = ap.clamp_stop_distance(distance)
        self.log_info(f"Слежение: {target}, дистанция {stop_m:.1f} м")
        refusal = approach_tools._lock_refusal(self, f"Слежение ({target}) не начато")
        if refusal is not None:
            return _with_target(refusal, target)
        feed = self._open_feed()
        try:
            found = self._find(said, target)
            if isinstance(found, MCPToolResult):
                return found
            sighting, who, sightings = found
            located = self._locate(sighting, target, sightings)
            if isinstance(located, MCPToolResult):
                return located
            pose, person, _source = located
            result = self._follow(feed, pose, fl.Track(person, sighting.stamp, self._clock(),
                                                       candidate_id=sighting.candidate_id), stop_m, target)
        finally:
            feed.close()
        feed_counts = getattr(feed, "counts", None)
        if feed_counts is not None and result.data is not None:
            result.data.setdefault("follow_counts", {}).update(dict(feed_counts))
        return _with_target(result, target, **who)

    # ------------------------------------------------------------------ цель Nav2

    def _goal_message(self, plan: ap.ApproachPlan, frame_id: str):
        from geometry_msgs.msg import PoseStamped  # noqa: PLC0415 - ROS-типы только в рантайме ноды

        pose = PoseStamped()
        pose.header.frame_id = frame_id
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = float(plan.goal[0]), float(plan.goal[1])
        pose.pose.orientation.z = math.sin(plan.heading / 2.0)
        pose.pose.orientation.w = math.cos(plan.heading / 2.0)
        return pose

    def _start(self, plan: ap.ApproachPlan, frame_id: str):
        """Цель слежения в Nav2: ``(метка, goal_handle, будущее итога)`` или отказ.

        Идёт поездка с деревом по умолчанию - сначала она снимается (#6302, C5): с другим деревом Nav2 цель слежения
        не принял бы, а поездка ехала бы дальше.
        """
        from nav2_msgs.action import NavigateToPose  # noqa: PLC0415

        if not self.nav_client.wait_for_server(timeout_sec=1.0):
            return _nav_failure(ao.NAV_SERVER_UNAVAILABLE)
        goal = NavigateToPose.Goal()
        goal.behavior_tree = FOLLOW_TREE
        mark = _GOAL_LEDGER.sent(FOLLOW_TREE)
        refused = _switch_tree(getattr(self, "goal_watch", None), FOLLOW_TREE, mark, self.node.get_logger())
        if refused is not None:
            _GOAL_LEDGER.withdrawn(mark)
            _GOAL_LEDGER.closed(mark)
            return refused
        goal.pose = self._goal_message(plan, frame_id)
        future = self.nav_client.send_goal_async(goal)
        accepted = wait_future(future, timeout_sec=GOAL_ACCEPT_TIMEOUT_S) and future.result() is not None
        handle = future.result() if accepted else None
        if handle is None or not handle.accepted:
            _GOAL_LEDGER.withdrawn(mark)
            _GOAL_LEDGER.closed(mark)
            if handle is None:
                self.controller_halt(ao.NAV_NO_RESPONSE)  # запрос цели ушёл: мог дойти позже (#4435)
            return _nav_failure(ao.NAV_NO_RESPONSE if handle is None else ao.NAV_REJECTED)
        return mark, handle, handle.get_result_async()

    def _stop_goal(self, handle, reason: str) -> None:
        """Снять цель слежения и погасить контроллер (как после неуспеха поездки, #4435)."""
        try:
            wait_future(handle.cancel_goal_async(), timeout_sec=2.0)
        except Exception as exc:  # noqa: BLE001 - отмена не прошла: гашение ниже всё равно остановит
            self.log_warning(f"#6036 отмена цели слежения: {exc}")
        self.controller_halt(reason)

    # ------------------------------------------------------------------ шаг слежения

    def _wanted(self, sighting: ap.Sighting) -> bool:
        """Кадр того, за кем едем: человек передней камеры (``follow_object`` - свой предмет)."""
        return ap.is_person(sighting)

    def _candidates(self, feed, sightings: List[ap.Sighting], now: MapPose) -> List[fl.Candidate]:
        """Точки людей в карте из новых кадров (глубина, иначе бокс + лидар) - по позе робота в момент кадра."""
        people = [s for s in sightings if self._wanted(s)]
        candidates = []
        for sighting in people:
            pose = _pose_then(feed, sighting.stamp, now)
            point = self._point_of(feed, sighting, people, (pose.x, pose.y), pose.theta or 0.0)
            if point is not None:
                candidates.append(fl.Candidate(point, sighting.stamp, sighting.candidate_id, look=sighting.look))
        return candidates

    def _point_of(self, feed, sighting: ap.Sighting, people, robot, yaw) -> Optional[ap.Vec2]:
        if sighting.map is not None:
            return sighting.map[0], sighting.map[1]
        if sighting.base is not None:
            return ap.base_to_map((sighting.base[0], sighting.base[1]), robot, yaw)
        body = ap.body_box(sighting, people)
        scan = feed.scan_at(sighting.stamp)
        camera = self._camera_intrinsics()
        if scan is None or camera is None:
            return None
        camera_tf, laser_tf = feed.static(body.frame_id), feed.static(scan.frame_id)
        if camera_tf is None or laser_tf is None:
            return None
        point = box_range.person_point(body, camera, camera_tf, scan, laser_tf)
        return None if point is None else ap.base_to_map(point, robot, yaw)

    def _camera_intrinsics(self) -> Optional[ap.Intrinsics]:
        if self._camera is None:
            self._camera = self._sensors.camera(approach_tools.CAMERA_INFO_WAIT_S)
        return self._camera

    def _first_plan(self, feed, pose: MapPose, track: fl.Track, stop_m: float) -> ap.ApproachPlan:
        """Первая цель - по тому же правилу, что следующие: в стену или в стол перед человеком Nav2 пути не построит,
        и слежение кончилось бы, не начавшись. Скан так и не пришёл - на прямой."""
        _first_scan(feed, self._clock, self._sleep)
        return fl.aim(track, (pose.x, pose.y), pose.theta or 0.0, stop_m, _obstacles(feed, pose))

    def _update(self, feed, track: fl.Track, stop_m: float, publisher, journal: FollowJournal) -> fl.Track:
        """Шаг: новые кадры и лидар → где человек и куда ехать (``core.follow.step``) → цель в ``goal_update``."""
        sightings = [s for s in feed.drain() if self._wanted(s)]
        journal.counts["frames"] += len(sightings)
        pose = feed.robot_pose()
        if not pose.ok:
            journal.counts["pose_failures"] += 1
            return track
        robot, yaw, before = (pose.x, pose.y), pose.theta or 0.0, track
        candidates = self._candidates(feed, sightings, pose)
        track, plan = fl.step(before, candidates, robot, yaw, stop_m, _obstacles(feed, pose), self._clock())
        journal.step(before, track, len(sightings), candidates)
        if plan is not None:
            publisher.publish(self._goal_message(plan, pose.frame_id))
            journal.goal(robot, track, plan)
        return track

    # ------------------------------------------------------------------ слежение целиком

    def _follow(self, feed, pose: MapPose, track: fl.Track, stop_m: float, target: str) -> MCPToolResult:
        from geometry_msgs.msg import PoseStamped  # noqa: PLC0415

        started = self._start(self._first_plan(feed, pose, track, stop_m), pose.frame_id)
        if isinstance(started, MCPToolResult):
            return started
        mark, handle, result_future = started
        publisher = shared_publisher(self.node, PoseStamped, GOAL_UPDATE_TOPIC, 10)
        watch = self.localization_watch.start() if self.localization_watch is not None else None
        journal = FollowJournal(self.log_info, self._clock)
        try:
            # #7025: «стой», пока цель летела к Nav2, застал бы её непринятой - снимаем сразу после приёма. Поездка,
            # поворот и шаг снимают слежение сами (``_switch_tree``, ``_clear_navigation``).
            with CALLS.cancel_on_end(lambda: handle.cancel_goal_async(), nav2_replaces=True):
                while True:
                    if result_future.done():
                        return self._finished(result_future, mark, handle, target, journal, watch)
                    if fl.lost(track, self._clock()):
                        self._stop_goal(handle, ao.NAV_CANCELED)
                        return _follow_result(FOLLOW_LOST, target, **journal.summary())
                    if fl.no_way(track, self._clock()):
                        self.log_warning(f"🧍 стою дольше {fl.NO_WAY_S:.0f} с, а до цели далеко - пути к ней нет")
                        self._stop_goal(handle, ao.NAV_ABORTED)
                        result = _nav_failure(ao.NAV_ABORTED)
                        result.data = {**(result.data or {}), **journal.summary()}
                        return result
                    if journal.followed_s() > FOLLOW_MAX_S:
                        self._stop_goal(handle, ao.NAV_TIMEOUT)
                        return _follow_result(FOLLOW_TIMEOUT, target, **journal.summary())
                    self._sleep(UPDATE_PERIOD_S)
                    track = self._update(feed, track, stop_m, publisher, journal)
        finally:
            _GOAL_LEDGER.closed(mark)
            if self.localization_watch is not None:
                self.localization_watch.stop(watch)

    def _finished(self, result_future, mark: int, handle, target: str, journal: FollowJournal, watch) -> MCPToolResult:
        """Цель слежения закончилась сама: «стой» (CANCELED), сторож локализации, вытеснение или отказ Nav2."""
        status = getattr(result_future.result(), "status", None)
        summary = journal.summary()
        guard = watch.guard_lost_reason() if watch is not None and hasattr(watch, "guard_lost_reason") else None
        outcome = ao.classify_nav_status(status)
        if guard is not None and ao.guard_outcome_supported():
            outcome = ao.nav_outcome(ao.NAV_LOCALIZATION_GUARD)
        proof = _preempted_by(mark, handle, getattr(self, "goal_watch", None), outcome.kind)
        # «Стой» снимает цель (CANCELED); сама цель слежения не завершается (KeepRunningUntilFailure), но успех -
        # тоже конец слежения, а не отказ. CANCELED после новой команды - не «стой»: слежение сняла поездка с другим
        # деревом (#6302, C5), поворот или шаг (#7025). Это вытеснение - ниже, молча.
        stopped = status == ao.GOAL_STATUS_CANCELED and guard is None and proof is None
        if stopped or status == ao.GOAL_STATUS_SUCCEEDED:
            return _follow_result(FOLLOW_STOPPED, target, **summary)
        result = _nav_failure(ao.NAV_PREEMPTED if proof else outcome.kind, status)
        result.data = {**(result.data or {}), **summary}
        if proof is not None:
            result.data["preempted_by"] = proof
        elif outcome.kind != ao.NAV_LOCALIZATION_GUARD:
            self.controller_halt(outcome.kind)
        return result
