"""Имена знакомых лиц темой ``/perception/people/names`` - чтобы ядро диалога сверяло имена до плана (vector3, доска
18.12.2026 01:58Z): «доложи начальнику» ушло в ``find_person(начальник)``, а такого имени у лиц нет - поручение пропало
вторым шагом вереницы (стенд HIL 18.12 01:40Z). Так же, как точки маршрута по ``/navigation/waypoints``.

Контракт (доска 18.12 01:58Z/02:03Z)::

    /perception/people/names   std_msgs/String (JSON), RELIABLE + TRANSIENT_LOCAL, depth 1
    {"version": 1, "stamp": <unix, с>, "people": [{"name": "Пётр Сергеевич", "aliases": ["Седой усач"]}]}

Имена - ровно те, по которым ищут ``find_person`` и ``approach_person`` (``ApproachPersonTool._ids_for``): поле ``name``
записи лица, затем кличка ``epithet``. Запись с именем - ``name`` = имя, ``aliases`` = кличка; без имени, но с кличкой -
``name`` = кличка; ни того ни другого - не идёт. Одинаковые имена (две «Маши») - одна строка, клички объединены.

Сообщение уходит при изменении и не реже раза в :data:`PUBLISH_EVERY_S`; галерея сверяется раз в
:data:`CHECK_EVERY_S` (``FaceStore.people()`` - копия под замком, десятки-сотни записей).
"""

from __future__ import annotations

import json
import time
from typing import Any, Callable, Dict, Iterable, List, Optional, Tuple

TOPIC = "/perception/people/names"
VERSION = 1
#: Не реже этого сообщение повторяется без изменений, с.
PUBLISH_EVERY_S = 5.0
#: Как часто сверяется галерея, с: новое имя уходит не позже этого.
CHECK_EVERY_S = 2.0


def names(people: Iterable[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Строки темы по записям ``FaceStore.people()``: ``[{"name", "aliases"}]``, по имени."""
    aliases: Dict[str, set] = {}
    for row in people:
        name = str(row.get("name") or "").strip()
        epithet = str(row.get("epithet") or "").strip()
        primary = name or epithet
        if not primary:
            continue
        known = aliases.setdefault(primary, set())
        if name and epithet and epithet != name:
            known.add(epithet)
    return [{"name": name, "aliases": sorted(aliases[name])} for name in sorted(aliases)]


def payload(entries: List[Dict[str, Any]], stamp: float) -> str:
    """JSON сообщения темы."""
    return json.dumps({"version": VERSION, "stamp": round(float(stamp), 3), "people": entries}, ensure_ascii=False)


def parse(text: Any) -> Tuple[str, ...]:
    """Имена и клички из сообщения темы одним списком. Чужой формат - пусто."""
    try:
        body = json.loads(text)
        if body["version"] != VERSION:
            return ()
        return tuple(name for row in body["people"] for name in (row["name"], *row["aliases"]))
    except (KeyError, TypeError, ValueError):
        return ()


class PeopleNamesTopic:
    """Издатель имён: при изменении и раз в :data:`PUBLISH_EVERY_S`."""

    def __init__(self, publish: Callable[[str], None], people: Callable[[], Iterable[Dict[str, Any]]], *,
                 clock: Callable[[], float] = time.time, log: Optional[Callable[[str], None]] = None) -> None:
        self._publish = publish
        self._people = people
        self._clock = clock
        self._log = log
        self._last: Optional[List[Dict[str, Any]]] = None
        self._sent_at: Optional[float] = None
        self._failed = False

    def tick(self) -> bool:
        """Сверить галерею; сообщение ушло - ``True``. Сбой чтения - строка в журнал один раз, без публикации."""
        now = self._clock()
        try:
            entries = names(self._people())
        except Exception as exc:  # noqa: BLE001 - галерея занята или сломана: тема молчит, узел жив
            if not self._failed and self._log is not None:
                self._log(f"[лица] имена для темы не читаются: {type(exc).__name__}: {exc}")
            self._failed = True
            return False
        self._failed = False
        due = self._sent_at is None or now - self._sent_at >= PUBLISH_EVERY_S
        if entries == self._last and not due:
            return False
        if entries != self._last and self._log is not None:
            self._log(f"[лица] {TOPIC}: имён {len(entries)}")
        self._publish(payload(entries, now))
        self._last, self._sent_at = entries, now
        return True


def attach(node: Any, people: Callable[[], Iterable[Dict[str, Any]]]) -> PeopleNamesTopic:
    """Завести издателя и таймер сверки на узле-владельце галереи. Первое сообщение уходит сразу."""
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy  # noqa: PLC0415
    from std_msgs.msg import String  # noqa: PLC0415

    qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
    publisher = node.create_publisher(String, TOPIC, qos)

    def publish(text: str) -> None:
        message = String()
        message.data = text
        publisher.publish(message)

    topic = PeopleNamesTopic(publish, people, log=node.get_logger().info)
    topic.tick()
    node.create_timer(CHECK_EVERY_S, topic.tick)
    return topic
