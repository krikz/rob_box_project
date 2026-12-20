#!/usr/bin/env python3
"""Узел пробы хода диалога: подаёт реплики по плану и пишет всё, что ходит по темам голоса и ТАРС (#6302).

Темы узел находит сам (по префиксам) и подписывается с QoS издателя, поэтому список тем и типов здесь не зашит.
Отсчёт плана идёт с момента, когда у темы реплик появился чужой подписчик ``dialog_node``, плюс ``settle_s``
(стартовая фраза робота и загрузка запасного синтеза).

Шаги плана (``plan.json``, поле ``steps``; ``at_s`` — секунды от начала отсчёта):

* ``{"at_s": 0, "say": "Роббокс, привет"}`` — реплика человека в ``/voice/stt/utterance``, как её шлёт ``stt_node``;
* ``{"at_s": 30, "tars": "ТАРС, привет"}`` — команда оператора в ``/avatar/command``, как её шлёт консоль;
* ``{"at_s": 60, "mark": "telegram_go"}`` — отметка-файл в каталоге отметок (её ждут подставные облака).

Журнал — строки JSON: ``{"t", "wall", "topic", "type", "data"}``; собственные события узла идут с ``topic: "driver"``.

Запуск: ``turn_driver.py <журнал.jsonl> <план.json> <каталог отметок>``
"""

from __future__ import annotations

import functools
import json
import sys
import time
from pathlib import Path
from typing import Any, Dict, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import String

from rob_box_dialog_msgs.msg import Utterance

NODE_NAME = "turn_trial"
UTTERANCE_TOPIC = "/voice/stt/utterance"
OPERATOR_TOPIC = "/avatar/command"
#: Кого ждём подписчиком реплик: с этого узла начинается ход.
DIALOG_NODE = "dialog_node"
#: Что записываем: темы диалога, речи, звука, тулов и ТАРС.
RECORDED_PREFIXES = ("/dialog/", "/voice/speech/", "/voice/tts/", "/voice/stt/", "/voice/sound/", "/voice/music/",
                     "/voice/speaker/", "/mcp/", "/avatar/")
#: Звук пишем счётчиком сообщений, а не содержимым.
AUDIO_TYPES = ("audio_common_msgs/msg/AudioData", "audio_common_msgs/msg/AudioDataStamped")
#: Темы, по которым в конце записывается, кто издаёт и кто слушает.
ENDPOINT_TOPICS = (UTTERANCE_TOPIC, "/voice/speech/request", "/voice/speech/event", "/dialog/output",
                   OPERATOR_TOPIC, "/avatar/command_result", "/mcp/execute", "/mcp/result")
#: Строки длиннее режутся: список тулов ``/mcp/tools`` — десятки килобайт. Ответ тула и итог ТАРС короче и целы.
TEXT_LIMIT = 4000
LIST_LIMIT = 8


def compact(value: Any) -> Any:
    """Значение сообщения для журнала: длинные строки и массивы обрезаны, вложенность сохранена."""
    if isinstance(value, dict):
        return {key: compact(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        head = [compact(item) for item in value[:LIST_LIMIT]]
        return head + [f"… ещё {len(value) - LIST_LIMIT}"] if len(value) > LIST_LIMIT else head
    if isinstance(value, str) and len(value) > TEXT_LIMIT:
        return value[:TEXT_LIMIT] + f"… (+{len(value) - TEXT_LIMIT})"
    if isinstance(value, float) and value != value:
        return "NaN"
    if isinstance(value, (bytes, bytearray)):
        return f"<{len(value)} байт>"
    return value


def operator_command(text: str, number: int) -> str:
    """Команда оператора, как её шлёт консоль площадки: JSON в ``std_msgs/String``."""
    return json.dumps({"source": "quest", "client_id": NODE_NAME, "text": text, "ts_ms": number}, ensure_ascii=False)


class TurnTrial(Node):
    def __init__(self, journal_path: str, plan: Dict[str, Any], marks_dir: Path) -> None:
        super().__init__(NODE_NAME)
        self._journal = open(journal_path, "a", encoding="utf-8")
        self._plan = plan
        self._marks_dir = marks_dir
        self._started = time.monotonic()
        self._ready_at: Optional[float] = None
        self._done_steps = 0
        self._recorded: Dict[str, Any] = {}
        self._audio_counts: Dict[str, int] = {}
        self._utterance_pub = self.create_publisher(Utterance, UTTERANCE_TOPIC, 10)
        self._operator_pub = self.create_publisher(String, OPERATOR_TOPIC, 10)
        self.create_timer(1.0, self._scan_topics)
        self.create_timer(0.2, self._tick)
        self.finished = False
        self._note("driver", {"event": "started", "plan": plan})

    def _note(self, topic: str, data: Any, type_name: str = "") -> None:
        now = time.time()
        record = {"t": round(time.monotonic() - self._started, 3),
                  "wall": time.strftime("%H:%M:%S", time.gmtime(now)) + f".{int(now * 1000) % 1000:03d}",
                  "topic": topic, "type": type_name, "data": data}
        self._journal.write(json.dumps(record, ensure_ascii=False, default=str) + "\n")
        self._journal.flush()

    def _scan_topics(self) -> None:
        for name, types in self.get_topic_names_and_types():
            if name in self._recorded or not name.startswith(RECORDED_PREFIXES):
                continue
            type_name = types[0]
            offered = [info.qos_profile for info in self.get_publishers_info_by_topic(name)]
            qos = QoSProfile(depth=50)
            if offered and all(profile.reliability == ReliabilityPolicy.BEST_EFFORT for profile in offered):
                qos.reliability = ReliabilityPolicy.BEST_EFFORT
            if offered and all(profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for profile in offered):
                qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
            try:
                message_class = get_message(type_name)
            except Exception as error:  # noqa: BLE001 - тип не собран в этом образе: честная строка в журнал
                self._recorded[name] = None
                self._note("driver", {"event": "type_unavailable", "topic": name, "type": type_name,
                                      "error": repr(error)})
                continue
            callback = functools.partial(self._on_message, name, type_name)
            self._recorded[name] = self.create_subscription(message_class, name, callback, qos)

    def _on_message(self, topic: str, type_name: str, message: Any) -> None:
        if type_name in AUDIO_TYPES:
            count = self._audio_counts.get(topic, 0) + 1
            self._audio_counts[topic] = count
            if count == 1:
                self._note(topic, {"audio": "first message"}, type_name)
            return
        self._note(topic, compact(message_to_ordereddict(message)), type_name)

    def _dialog_listens(self) -> bool:
        listeners = {info.node_name for info in self.get_subscriptions_info_by_topic(UTTERANCE_TOPIC)}
        return DIALOG_NODE in listeners

    def _run_step(self, step: Dict[str, Any]) -> None:
        if "say" in step:
            message = Utterance()
            message.text, message.source, message.provider = step["say"], Utterance.SOURCE_RESPEAKER, "yandex"
            self._utterance_pub.publish(message)
        elif "tars" in step:
            self._operator_pub.publish(String(data=operator_command(step["tars"], self._done_steps + 1)))
        elif "mark" in step:
            (self._marks_dir / step["mark"]).write_text("ok", encoding="utf-8")
        self._note("driver", {"event": "step", "number": self._done_steps + 1, **step})

    def _finish(self) -> None:
        nodes = sorted(f"{namespace.rstrip('/')}/{name}" for name, namespace in self.get_node_names_and_namespaces())
        self._note("driver", {"event": "graph", "nodes": nodes, "audio": self._audio_counts,
                              "topics": sorted(topic for topic, sub in self._recorded.items() if sub)})
        for topic in ENDPOINT_TOPICS:
            self._note("driver", {
                "event": "endpoints", "topic": topic,
                "publishers": sorted({info.node_name for info in self.get_publishers_info_by_topic(topic)}),
                "subscribers": sorted({info.node_name for info in self.get_subscriptions_info_by_topic(topic)})})
        self._note("driver", {"event": "finished"})
        self.finished = True

    def _tick(self) -> None:
        now = time.monotonic()
        if self._ready_at is None:
            if self._dialog_listens():
                self._ready_at = now
                self._note("driver", {"event": "dialog_ready"})
            elif now - self._started > self._plan["wait_dialog_s"]:
                self._note("driver", {"event": "no_dialog", "waited_s": self._plan["wait_dialog_s"]})
                self.finished = True
            return
        clock = now - self._ready_at - self._plan["settle_s"]
        steps = self._plan["steps"]
        while self._done_steps < len(steps) and clock >= steps[self._done_steps]["at_s"]:
            self._run_step(steps[self._done_steps])
            self._done_steps += 1
        last_at = steps[-1]["at_s"] if steps else 0.0
        if self._done_steps == len(steps) and clock >= last_at + self._plan["tail_s"]:
            self._finish()


def main() -> None:
    journal_path, plan_path, marks_dir = sys.argv[1], sys.argv[2], Path(sys.argv[3])
    plan = json.loads(Path(plan_path).read_text(encoding="utf-8"))
    rclpy.init()
    node = TurnTrial(journal_path, plan, marks_dir)
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
