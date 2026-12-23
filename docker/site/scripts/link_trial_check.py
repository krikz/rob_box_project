#!/usr/bin/env python3
"""Сверка пробы всего линка со стороны площадки: что дошло от «робота» через шлюз и ворота (#6302).

Запускается в образе консоли, в сети роутера площадки пробы (docker/site/compose.link-trial.yaml), когда «робот»
(``link_trial_robot.py``) уже поднят:

    docker run --rm --name link-trial-check --network container:link-trial-site-router \
        -e ROS_DOMAIN_ID=0 -e ROS_DISTRO=lyrical -e RMW_IMPLEMENTATION=rmw_zenoh_cpp \
        -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e ROBOT_ID=<ID робота> -e ZENOH_LISTEN_IP=127.0.0.1 \
        -v "$PWD/../common/scripts:/ros_scripts:ro" -v "$PWD/../common/config:/common_config:ro" \
        -v "$PWD/scripts/link_trial_check.py:/probe.py:ro" \
        --entrypoint /ros_scripts/ros_with_namespace.sh <образ консоли> \
        bash -c 'source /opt/ros/$ROS_DISTRO/setup.bash; source /ws/install/setup.bash; python3 /probe.py'

Печатает строку на проверку и итог: ``ПРОБА ЛИНКА: OK`` (код 0) или ``ПРОБА ЛИНКА: ОТКАЗ`` с перечнем (код 1).
Нет одометрии за 40 с — линк не поднялся, код 2.

Что проверяет:

* темы от робота: одометрия; цветная камера и звук TTS — сообщения с ``uint8[]`` (на Lyrical это ключ ``…/_buf_cpu``),
  байты сверяются целиком; потолочная камера прорежена шлюзом;
* тема вне белого списка до площадки не дошла;
* «защёлкнутые» темы: историю ``/voice/wake_words`` поздний подписчик получает, историю карты ``/rtabmap/map`` — нет
  (она площадке запрещена), а решётка одним ответом ``get_map`` и новая публикация карты доходят;
* звук оператора ``/audio/quest_in`` дошёл до робота;
* службы руля и лиц отвечают, снимок на 150 КБ цел; служба вне белого списка не отвечает;
* цель Nav2 через мост консоли ``Nav2GoalBridge``: принята, обратная связь, «доехал»; отмена; отказ сервера;
  отказ «пути нет» — с причиной, которую называет сам Nav2 1.5 (код ошибки в итоге цели, #6472);
* стыковка через мост консоли ``DockBridge`` (плитка «СТАНЦИЯ», #6302): «встал» с шагами, отмена, съезд и отказ
  «станции нет в базе» с причиной по коду сервера; образ без моста стыковки или без ``DockRobot`` — пропуск, не отказ;
* сама консоль пробы (её ``/healthz``): слышит «робота» и не нашла тем с другой версией сообщения.
"""

from __future__ import annotations

import json
import sys
import threading
import time
import urllib.error
import urllib.request
from typing import Optional

import rclpy
from audio_common_msgs.msg import AudioData
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.srv import GetMap
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from std_srvs.srv import Trigger

from rob_box_perception_msgs.srv import People
from rob_box_quest.core import nav_goal
from rob_box_quest.core.nav_goal import (
    STATE_ABORTED,
    STATE_ACCEPTED,
    STATE_ACTIVE,
    STATE_CANCELED,
    STATE_REJECTED,
    STATE_SUCCEEDED,
    TERMINAL_STATES,
    NavGoalRequest,
)
from rob_box_quest.nav2_goal import create_nav2_goal_bridge
from rob_box_supervisor_msgs.srv import ExecuteCommand

ODOM_TOPIC = "/odom"
COLOR_TOPIC = "/camera/camera/color/image_raw/compressed"
CEILING_TOPIC = "/ceiling_camera/image_raw/compressed"
TTS_AUDIO_TOPIC = "/avatar/tts/audio"
QUEST_AUDIO_TOPIC = "/audio/quest_in"
LATCHED_TOPIC = "/voice/wake_words"
MAP_TOPIC = "/rtabmap/map"
GET_MAP_SERVICE = "/rtabmap/rtabmap/get_map"
OFF_LIST_TOPIC = "/link_trial/off_list"
OFF_LIST_SERVICE = "/link_trial/off_list_service"
REPUBLISH_MAP_FILTER = "link_trial:republish_map"

# Те же числа, что у «робота» (link_trial_robot.py): сверяет тест.
BASE_HZ = 10.0
CEILING_HZ = 15.0
FRAME_BYTES = 20_000
AUDIO_BYTES = 960
PHOTO_BYTES = 150_000
MAP_SIDE = 10

# От цели Nav2 с y ниже этого «робот» отказывается: «пути нет». То же число у «робота».
NAV_NO_PATH_BELOW_Y = -0.5
# Причина ``nav_status``, которой мост консоли называет код планировщика ``NO_VALID_PATH`` из итога цели Nav2 1.5
# (``rob_box_quest/core/nav_goal.py``, #6472); на мостике под неё текст «СДАЛСЯ: нет пути».
NAV_NO_PATH_REASON = "nav2_error_planner_no_valid_path"

# Станция в базе «робота» и причина, которой мост консоли называет код DOCK_NOT_IN_DB (core/dock.py). То же у «робота».
DOCK_ID = "home"
DOCK_NOT_IN_DB_REASON = "dock_not_in_db"

# /healthz консоли пробы: сверка идёт в сети роутера площадки, где узел консоли слушает петлевой адрес
# (WS_PORT в compose.link-trial.yaml).
CONSOLE_HEALTH_URL = "http://127.0.0.1:8766/healthz"
# Одометрия «робота» идёт 10 раз в секунду: консоль, которая слышала её дольше стольких миллисекунд назад, не слышит.
CONSOLE_ROBOT_MAX_AGE_MS = 2000

LINK_UP_TIMEOUT_S = 40.0
# Сколько ждать историю «защёлкнутой» темы после того, как линк поднялся. За это же время история карты прийти
# не должна.
LATCHED_WAIT_S = 3.0
LISTEN_S = 8.0
QUEST_AUDIO_HZ = 20.0
# Доля ожидаемого числа сообщений, с которой поток считается дошедшим: проба ловит «не идёт вовсе», а не потери.
ENOUGH = 0.6
# Потолочная камера: шлюз пропускает не чаще 6 сообщений в секунду (whitelist.yaml → downsampling). Издатель шлёт 15.
CEILING_PASSED_HZ = (3.0, 7.5)


def pattern(size: int, seed: int = 0) -> bytes:
    return bytes((index * 7 + seed) % 251 for index in range(size))


class Listener(Node):
    """Подписки площадки и издатель звука оператора; счёт идёт только в окне замера."""

    def __init__(self) -> None:
        super().__init__("link_trial_check")
        self.counting = False
        self.seen_odom = threading.Event()
        self.counts = {ODOM_TOPIC: 0, COLOR_TOPIC: 0, CEILING_TOPIC: 0, TTS_AUDIO_TOPIC: 0, OFF_LIST_TOPIC: 0}
        self.damaged = {COLOR_TOPIC: 0, TTS_AUDIO_TOPIC: 0}
        self.quest_audio_sent = 0
        self.latched_seen = 0
        self.maps_seen = 0
        self._frame = pattern(FRAME_BYTES)
        self._audio = pattern(AUDIO_BYTES, seed=3)
        self.create_subscription(Odometry, ODOM_TOPIC, self._on_odom, 10)
        self.create_subscription(CompressedImage, COLOR_TOPIC, self._on_color, 10)
        self.create_subscription(CompressedImage, CEILING_TOPIC, lambda _m: self._count(CEILING_TOPIC), 10)
        self.create_subscription(AudioData, TTS_AUDIO_TOPIC, self._on_tts_audio, 10)
        self.create_subscription(String, OFF_LIST_TOPIC, lambda _m: self._count(OFF_LIST_TOPIC), 10)
        # Подписки «позднего подписчика»: «робот» издал эти темы один раз, до старта сверки.
        latched = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.create_subscription(String, LATCHED_TOPIC, self._on_latched, latched)
        self.create_subscription(OccupancyGrid, MAP_TOPIC, self._on_map, latched)
        self._quest_audio = self.create_publisher(AudioData, QUEST_AUDIO_TOPIC, 10)
        self.create_timer(1.0 / QUEST_AUDIO_HZ, self._send_quest_audio)

    def _count(self, topic: str) -> None:
        if self.counting:
            self.counts[topic] += 1

    def _on_odom(self, _message: Odometry) -> None:
        self.seen_odom.set()
        self._count(ODOM_TOPIC)

    def _on_color(self, message: CompressedImage) -> None:
        self._count(COLOR_TOPIC)
        if self.counting and bytes(message.data) != self._frame:
            self.damaged[COLOR_TOPIC] += 1

    def _on_tts_audio(self, message: AudioData) -> None:
        self._count(TTS_AUDIO_TOPIC)
        if self.counting and bytes(message.data) != self._audio:
            self.damaged[TTS_AUDIO_TOPIC] += 1

    def _on_latched(self, _message: String) -> None:
        self.latched_seen += 1

    def _on_map(self, _message: OccupancyGrid) -> None:
        self.maps_seen += 1

    def _send_quest_audio(self) -> None:
        if self.counting:
            self._quest_audio.publish(AudioData(data=self._audio))
            self.quest_audio_sent += 1


class Report:
    def __init__(self) -> None:
        self.failed: list[str] = []

    def line(self, name: str, ok: bool, detail: str) -> None:
        print(f"{'OK   ' if ok else 'ОТКАЗ'} {name}: {detail}", flush=True)
        if not ok:
            self.failed.append(name)


def call(node: Node, client, request, timeout_s: float):
    """Ответ службы или None, если его нет за срок. Узел крутит другой поток — здесь только ожидание."""
    future = client.call_async(request)
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if future.done():
            return future.result()
        time.sleep(0.02)
    future.cancel()
    return None


def check_latched(listener: Listener, report: Report, people) -> None:
    """«Защёлкнутые» темы: историю малой темы шлюз отдаёт, историю карты — нет; карта приходит ответом и новой темой."""
    time.sleep(LATCHED_WAIT_S)
    report.line(
        "история «защёлкнутой» темы /voice/wake_words",
        listener.latched_seen >= 1,
        f"поздний подписчик получил {listener.latched_seen} (издана один раз, до старта сверки)",
    )
    report.line(
        "история карты /rtabmap/map площадке запрещена",
        listener.maps_seen == 0,
        f"поздний подписчик получил {listener.maps_seen} (должно быть 0)",
    )
    get_map = listener.create_client(GetMap, GET_MAP_SERVICE)
    answer = call(listener, get_map, GetMap.Request(), 5.0) if get_map.wait_for_service(timeout_sec=10.0) else None
    cells = len(answer.map.data) if answer is not None else 0
    report.line(
        "служба карты get_map",
        answer is not None and answer.map.info.width == MAP_SIDE and cells == MAP_SIDE * MAP_SIDE,
        f"решётка {cells} клеток из {MAP_SIDE * MAP_SIDE}" if answer is not None else "ответа нет",
    )
    before = listener.maps_seen
    if people.wait_for_service(timeout_sec=10.0):
        call(listener, people, People.Request(op=People.Request.OP_LIST, filter=REPUBLISH_MAP_FILTER), 5.0)
    deadline = time.monotonic() + LATCHED_WAIT_S
    while listener.maps_seen == before and time.monotonic() < deadline:
        time.sleep(0.05)
    report.line(
        "новая публикация карты /rtabmap/map",
        listener.maps_seen == before + 1,
        f"получено {listener.maps_seen - before} (издана одна, по просьбе сверки)",
    )


def check_topics(listener: Listener, report: Report) -> None:
    listener.counting = True
    time.sleep(LISTEN_S)
    listener.counting = False
    time.sleep(0.5)  # звук оператора, уже ушедший в линк, должен успеть дойти до робота
    enough = int(BASE_HZ * LISTEN_S * ENOUGH)
    report.line(
        "одометрия",
        listener.counts[ODOM_TOPIC] >= enough,
        f"{listener.counts[ODOM_TOPIC]} сообщений за {LISTEN_S:.0f} с (нужно не меньше {enough})",
    )
    for name, topic in (("цветная камера (uint8[])", COLOR_TOPIC), ("звук TTS (uint8[])", TTS_AUDIO_TOPIC)):
        count, damaged = listener.counts[topic], listener.damaged[topic]
        report.line(
            name,
            count >= enough and damaged == 0,
            f"{count} сообщений за {LISTEN_S:.0f} с (нужно не меньше {enough}), с искажёнными байтами {damaged}",
        )
    ceiling_hz = listener.counts[CEILING_TOPIC] / LISTEN_S
    low, high = CEILING_PASSED_HZ
    report.line(
        "потолочная камера прорежена шлюзом",
        low <= ceiling_hz <= high,
        f"{ceiling_hz:.1f} сообщений в секунду при {CEILING_HZ:.0f} у издателя (шлюз пропускает {low:.0f}–{high:.1f})",
    )
    off_list = listener.counts[OFF_LIST_TOPIC]
    report.line("тема вне белого списка", off_list == 0, f"{off_list} сообщений (должно быть 0)")


def robot_heard(listener: Listener, people) -> Optional[int]:
    """Сколько сообщений звука оператора «робот» получил с начала своей работы; None — служба лиц не ответила.

    Счётчик у «робота» общий на все сверки, поэтому сверка берёт разницу до и после своего окна.
    """
    if not people.wait_for_service(timeout_sec=10.0):
        return None
    listed = call(listener, people, People.Request(op=People.Request.OP_LIST), 5.0)
    if listed is None or not listed.data_json:
        return None
    return int(json.loads(listed.data_json).get("quest_audio_heard", 0))


def check_services(listener: Listener, report: Report, people, heard_before: Optional[int]) -> None:
    execute = listener.create_client(ExecuteCommand, "/supervisor/execute")
    seen = execute.wait_for_service(timeout_sec=10.0)
    answer = call(listener, execute, ExecuteCommand.Request(), 5.0) if seen else None
    answered = answer is not None
    report.line("служба руля /supervisor/execute", answered, "ответила" if answered else "ответа нет")

    heard_after = robot_heard(listener, people)
    enough = int(listener.quest_audio_sent * ENOUGH)
    if heard_before is None or heard_after is None:
        report.line(
            "звук оператора /audio/quest_in (uint8[], к роботу)",
            False,
            "счётчик робота не прочитан: служба лиц не ответила",
        )
    else:
        heard = heard_after - heard_before
        report.line(
            "звук оператора /audio/quest_in (uint8[], к роботу)",
            listener.quest_audio_sent > 0 and heard >= enough,
            f"робот получил {heard} из {listener.quest_audio_sent} (нужно не меньше {enough})",
        )
    photo = call(listener, people, People.Request(op=People.Request.OP_PHOTO, person_id="0123abcd"), 10.0)
    size = len(photo.jpeg) if photo is not None else 0
    report.line(
        "служба лиц /perception/people, снимок uint8[]",
        photo is not None and bytes(photo.jpeg) == pattern(PHOTO_BYTES),
        f"{size} байт из {PHOTO_BYTES}" + ("" if photo is not None else " — ответа нет"),
    )

    off_list = listener.create_client(Trigger, OFF_LIST_SERVICE)
    off_list.wait_for_service(timeout_sec=3.0)
    leaked = call(listener, off_list, Trigger.Request(), 3.0)
    report.line(
        "служба вне белого списка",
        leaked is None,
        "ответа нет" if leaked is None else "ответила — шлюз пропустил вызов мимо белого списка",
    )


def check_nav2(listener: Listener, report: Report) -> None:
    events: list[dict] = []
    bridge = create_nav2_goal_bridge(listener, emit=events.append)
    if bridge is None:
        report.line("цель Nav2", False, "в образе нет nav2_msgs — мост консоли не собрался")
        return

    def states(seq: int) -> list[str]:
        return [event["state"] for event in events if event.get("seq") == seq]

    def wait(predicate, limit_s: float) -> bool:
        deadline = time.monotonic() + limit_s
        while time.monotonic() < deadline:
            if predicate():
                return True
            time.sleep(0.05)
        return False

    def finished(seq: int) -> bool:
        return any(state in TERMINAL_STATES for state in states(seq))

    def send(request: NavGoalRequest, limit_s: float = 20.0):
        """Отправить цель. Пока сервер действия площадке не виден, мост отвечает nav2_unavailable — повторяем."""
        deadline = time.monotonic() + limit_s
        while True:
            nack = bridge.send_goal(request)
            if nack is None or time.monotonic() >= deadline:
                return nack
            time.sleep(0.2)

    nack = send(NavGoalRequest(seq=1, x=2.0, y=1.0, yaw=0.5))
    wait(lambda: finished(1), 20.0)
    got = states(1)
    # Порядок «принята» и «едет» здесь не сверяется: это дело моста консоли и его тестов, а не линка.
    report.line(
        "цель Nav2: принята, едет, доехал",
        STATE_ACCEPTED in got and STATE_ACTIVE in got and got[-1:] == [STATE_SUCCEEDED],
        " → ".join(got) or f"событий нет (ответ моста: {nack})",
    )

    send(NavGoalRequest(seq=2, x=3.0, y=0.0, yaw=0.0))
    wait(lambda: STATE_ACTIVE in states(2), 10.0)
    bridge.cancel()
    wait(lambda: finished(2), 20.0)
    got = states(2)
    report.line("цель Nav2: отмена оператором", got[-1:] == [STATE_CANCELED], " → ".join(got) or "событий нет")

    send(NavGoalRequest(seq=3, x=-1.0, y=0.0, yaw=0.0))
    wait(lambda: finished(3), 20.0)
    got = states(3)
    report.line("цель Nav2: отказ сервера", got == [STATE_REJECTED], " → ".join(got) or "событий нет")

    send(NavGoalRequest(seq=4, x=2.0, y=NAV_NO_PATH_BELOW_Y - 1.0, yaw=0.0))
    wait(lambda: finished(4), 20.0)
    got = states(4)
    reasons = [event.get("reason") for event in events if event.get("seq") == 4 and event["state"] == STATE_ABORTED]
    name, expected = abort_reason_expectation()
    report.line(
        name,
        got[-1:] == [STATE_ABORTED] and reasons == [expected],
        f"{' → '.join(got) or 'событий нет'}; причина: {reasons[0] if reasons and reasons[0] else 'нет'}",
    )


def check_dock(listener: Listener, report: Report) -> None:
    """Стыковка через мост консоли (#6302): тот же ``DockBridge``, что у плитки «СТАНЦИЯ», — через шлюз к «роботу»."""
    try:
        from rob_box_quest.dock_bridge import create_dock_bridge
    except ImportError:
        report.line("стыковка", True, "образ консоли старше #6630 — моста стыковки нет, проверять нечего")
        return
    events: list[dict] = []
    bridge = create_dock_bridge(listener, emit=events.append, dock_id=DOCK_ID)
    wrong = create_dock_bridge(listener, emit=events.append, dock_id=DOCK_ID + "-nope")
    if bridge is None or wrong is None:
        report.line("стыковка", True, "в образе нет DockRobot (Nav2 Humble) — проверять нечего")
        return

    def states(seq: int) -> list[str]:
        return [event["state"] for event in events if event.get("seq") == seq]

    def finished(seq: int) -> bool:
        return any(state in TERMINAL_STATES for state in states(seq))

    def wait(predicate, limit_s: float) -> bool:
        deadline = time.monotonic() + limit_s
        while time.monotonic() < deadline:
            if predicate():
                return True
            time.sleep(0.05)
        return False

    def send(target, seq: int, action: str, limit_s: float = 20.0):
        """Пока сервер стыковки площадке не виден, мост отвечает dock_unavailable — повторяем."""
        deadline = time.monotonic() + limit_s
        while True:
            nack = target.send(seq, action)
            if nack is None or time.monotonic() >= deadline:
                return nack
            time.sleep(0.2)

    nack = send(bridge, 1, "dock")
    wait(lambda: finished(1), 20.0)
    got = states(1)
    steps = [event.get("step") for event in events if event.get("seq") == 1 and event.get("step")]
    report.line(
        "стыковка: принята, шаги, встал",
        STATE_ACCEPTED in got and got[-1:] == [STATE_SUCCEEDED] and "controlling" in steps,
        f"{' → '.join(got) or f'событий нет (ответ моста: {nack})'}; шаги: {', '.join(dict.fromkeys(steps)) or 'нет'}",
    )

    send(bridge, 2, "dock")
    wait(lambda: STATE_ACTIVE in states(2), 10.0)
    bridge.cancel()
    wait(lambda: finished(2), 20.0)
    got = states(2)
    report.line("стыковка: отмена оператором", got[-1:] == [STATE_CANCELED], " → ".join(got) or "событий нет")

    send(bridge, 3, "undock")
    wait(lambda: finished(3), 20.0)
    got = states(3)
    report.line("съезд со станции", got[-1:] == [STATE_SUCCEEDED], " → ".join(got) or "событий нет")

    send(wrong, 4, "dock")
    wait(lambda: finished(4), 20.0)
    got = states(4)
    reasons = [event.get("reason") for event in events if event.get("seq") == 4 and event["state"] == STATE_ABORTED]
    report.line(
        "стыковка: отказ «станции нет в базе» с причиной от сервера",
        got[-1:] == [STATE_ABORTED] and reasons == [DOCK_NOT_IN_DB_REASON],
        f"{' → '.join(got) or 'событий нет'}; причина: {reasons[0] if reasons and reasons[0] else 'нет'}",
    )


def abort_reason_expectation() -> tuple[str, Optional[str]]:
    """Что ждать от отказа «пути нет»: имя проверки и причину в ``nav_status``.

    Причину называет сам Nav2, и только 1.5: у Nav2 Humble итог цели пуст. Мост консоли переводит код в причину
    с #6472; образ старше причину не называет — отказ доходит без неё, и это не отказ линка.
    """
    if "error_code" not in NavigateToPose.Result.get_fields_and_field_types():
        return "цель Nav2: отказ (итог цели у этого Nav2 без кода — причины нет)", None
    if not hasattr(nav_goal, "nav2_error_names"):
        return "цель Nav2: отказ (образ консоли старше #6472 — причину Nav2 не называет)", None
    return "цель Nav2: отказ с причиной от Nav2", NAV_NO_PATH_REASON


def check_console(report: Report) -> None:
    """Что видит сама консоль пробы: слышит ли она «робота» и совпали ли версии сообщений (``/healthz``)."""
    try:
        with urllib.request.urlopen(CONSOLE_HEALTH_URL, timeout=5.0) as response:  # noqa: S310 — петлевой адрес
            robot = json.loads(response.read().decode("utf-8")).get("robot") or {}
    except (urllib.error.URLError, OSError, ValueError) as error:
        report.line("консоль пробы отвечает на /healthz", False, f"{type(error).__name__}: {error}")
        return
    age_ms = robot.get("age_ms")
    heard = isinstance(age_ms, int) and 0 <= age_ms <= CONSOLE_ROBOT_MAX_AGE_MS
    report.line(
        "консоль слышит робота",
        heard,
        f"одометрия {age_ms} мс назад (нужно от 0 до {CONSOLE_ROBOT_MAX_AGE_MS})",
    )
    if "type_mismatch" not in robot:
        # Образ консоли без сверки типов (до #6448): поля нет — судить не по чему, и это не отказ линка.
        report.line(
            "версии сообщений у консоли и робота",
            True,
            "консоль поле type_mismatch не отдаёт — образ старше #6448",
        )
        return
    mismatch = robot["type_mismatch"]
    report.line(
        "версии сообщений у консоли и робота",
        mismatch == [],
        "совпадают" if mismatch == [] else "расходятся: " + ", ".join(str(name) for name in mismatch),
    )


def main() -> int:
    rclpy.init()
    listener = Listener()
    # Исполнитель — тот же, что у узла консоли (quest_node.main): мосты Nav2 и стыковки проверяются под ним.
    executor = EventsExecutor()
    executor.add_node(listener)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        if not listener.seen_odom.wait(LINK_UP_TIMEOUT_S):
            print(
                f"ПРОБА ЛИНКА: одометрии нет за {LINK_UP_TIMEOUT_S:.0f} с — линк не поднялся или «робот» не запущен",
                flush=True,
            )
            return 2
        report = Report()
        people = listener.create_client(People, "/perception/people")
        check_latched(listener, report, people)
        heard_before = robot_heard(listener, people)
        check_topics(listener, report)
        check_services(listener, report, people, heard_before)
        check_nav2(listener, report)
        check_dock(listener, report)
        check_console(report)
    finally:
        executor.shutdown(timeout_sec=2.0)
        rclpy.try_shutdown()
    if report.failed:
        print("ПРОБА ЛИНКА: ОТКАЗ — " + "; ".join(report.failed), flush=True)
        return 1
    print("ПРОБА ЛИНКА: OK", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
