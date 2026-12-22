"""Издатель раскладки меток потолка (#6760): ``/ceiling_tags/layout`` на роботе — раскладка АКТИВНОЙ карты.

В симе раскладку издаёт ``rob_box_sim.ceiling_tags_layout`` из файла мира. На роботе файл снимает сам робот
(``ceiling_tags_survey_node``, ``docs/runbooks/ceiling-tags-survey.md``) в кадре ``map`` своей карты и кладёт рядом
с базой: ``/maps/place-a.db`` → ``/maps/place-a.tags.json``, ``/maps/place-a/rtabmap.db`` →
``/maps/place-a/rtabmap.tags.json``. Эта нода отдаёт его консоли и шлему (#5888) и ``ceiling_relocalization_node``
(#5896) так же, как сим: защёлкнутая строка ``std_msgs/String``, повтор раз в ``repeat_s`` (5 с).

Какая база активна — ``rob_box_perception.active_map`` (правило rtabmap). Каждый такт нода смотрит заново: сменилась
карта (``load_database``), сама база или файл раскладки — решает ещё раз.

* Раскладка издаётся, только если снята по этой самой базе: штамп первого узла в файле и в базе один. «Начни съёмку»
  с тем же именем стирает базу, а файл раскладки рядом остаётся — от прежнего кадра ``map``. Перелокализация по нему
  уводила бы верную позу.
* Издавать нечего (файла нет, он от другой карты, база пуста) — молчит. Если раньше издавала — издаёт пустую
  (``tags: {}``), чтобы шлем не рисовал метки чужой карты.
* Раскладку издаёт кто-то ещё (стенд HIL: сим из мира) — молчит, пока тот издаёт: на стенде карта и метки — сима.
* ``layout_file`` задан — издаёт только его, за активной картой не следит и отпечаток не сверяет.

Только чтение: ``/maps`` смонтирован в ``perception`` с ``:ro``.
"""

from __future__ import annotations

import json
import sqlite3
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, NamedTuple, Optional, Tuple

from rob_box_perception.active_map import (
    DEFAULT_DB,
    DEFAULT_STATE,
    MAP_STAMP_KEY,
    MAPS_ROOT,
    first_node_stamp,
    layout_path_for,
    map_name_for,
    resolve_active_db,
    same_stamp,
    stamp_text,
)
from rob_box_perception.ceiling_relocalization import parse_layout
from rob_box_perception.ros_exit import shutdown_rclpy
from rob_box_perception.utils.log_by_level import log_by_level

LAYOUT_TOPIC = "/ceiling_tags/layout"
RUNBOOK = "docs/runbooks/ceiling-tags-survey.md"


def layout_message(layout: object) -> str:
    """Раскладка из файла → JSON темы: только кадр ``map``, метки по номеру, без пробелов.

    Кадр не ``map`` или меток нет — ``ValueError``: такую раскладку потребители всё равно отбросят.
    """
    if not isinstance(layout, dict):
        raise ValueError("в файле не раскладка")
    if layout.get("frame") != "map":
        raise ValueError(f"кадр раскладки {layout.get('frame')!r}: на роботе нужен map")
    raw = layout.get("tags")
    if not isinstance(raw, dict) or not raw:
        raise ValueError("в раскладке нет меток")
    out = dict(layout)
    out["tags"] = {str(tag_id): tag for tag_id, tag in sorted(raw.items(), key=lambda item: int(item[0]))}
    message = json.dumps(out, ensure_ascii=False, separators=(",", ":"))
    tags, _frame = parse_layout(message)
    if len(tags) != len(raw):
        raise ValueError(f"в раскладке {len(raw) - len(tags)} меток без x/y")
    return message


def load_message(path: Path) -> str:
    return layout_message(json.loads(path.read_text(encoding="utf-8")))


def empty_message(map_name: str) -> str:
    """Раскладка без меток: у активной карты своей нет, а прежняя была от другой карты."""
    return json.dumps(
        {"version": 1, "frame": "map", "source": "none", "map": map_name, "tags": {}},
        ensure_ascii=False,
        separators=(",", ":"),
    )


def require_same_map(message: str, db: str) -> None:
    """Раскладка снята по базе ``db``, иначе — ``ValueError`` с причиной. Базу не прочесть — ``sqlite3.Error``."""
    surveyed = json.loads(message).get(MAP_STAMP_KEY)
    if not isinstance(surveyed, (int, float)):
        raise ValueError(f"по какой карте снята, не сказано (нет {MAP_STAMP_KEY}), снять заново — {RUNBOOK}")
    first_node = first_node_stamp(db)
    if first_node is None:
        raise ValueError("в базе карты ещё нет ни одного узла")
    if not same_stamp(surveyed, first_node):
        raise ValueError(
            f"снята по другой карте — той, что начата {stamp_text(surveyed)}, а эта начата {stamp_text(first_node)}; "
            f"снять заново — {RUNBOOK}"
        )


class Target(NamedTuple):
    """Что издавать: файл раскладки, база карты (``None`` — файл задан руками), имя карты и почему так."""

    path: Path
    db: Optional[str]
    name: str
    why: str


@dataclass
class Tick:
    """Что делать на такте: ``message`` — издать (``None`` — молчать), ``note`` — строка в журнал."""

    message: Optional[str]
    note: Optional[str] = None
    level: str = "info"


def _file_mark(path: Path) -> Optional[Tuple[int, int]]:
    """Время и размер файла: сменились — читать заново. Файла нет — ``None``."""
    try:
        stat = path.stat()
    except OSError:
        return None
    return stat.st_mtime_ns, stat.st_size


class ActiveLayout:
    """Раскладка активной карты: раз в такт смотрит базу и файл, перечитывает при смене."""

    def __init__(
        self,
        state_path: str = DEFAULT_STATE,
        default_db: str = DEFAULT_DB,
        maps_root: str = MAPS_ROOT,
        layout_file: str = "",
    ) -> None:
        self.state_path = state_path
        self.default_db = default_db
        self.maps_root = maps_root
        self.layout_file = layout_file
        self._seen: Optional[tuple] = None
        self._message: Optional[str] = None
        self._said: Optional[str] = None
        self._published_real = False
        #: Тему издаёт кто-то ещё (сим на стенде HIL) — молчим.
        self.yielded = False

    def _target(self) -> Target:
        if self.layout_file:
            path = Path(self.layout_file)
            return Target(path, None, path.stem, "задан файлом")
        db, reason = resolve_active_db(self.state_path, self.default_db, self.maps_root)
        return Target(layout_path_for(db), db, map_name_for(db, self.maps_root), f"активная карта {db} ({reason})")

    def tick(self) -> Tick:
        target = self._target()
        layout_mark = _file_mark(target.path)
        seen = (target.path, target.db, layout_mark, _file_mark(Path(target.db)) if target.db else None)
        if seen == self._seen:
            return Tick(self._message)
        self._seen = seen
        if layout_mark is None:
            return self._withhold(target, f"раскладки {target.path} нет ({target.why})", "info")
        try:
            message = load_message(target.path)
            if target.db:
                require_same_map(message, target.db)
        except (OSError, ValueError) as error:
            return self._withhold(target, f"раскладка {target.path}: {error}")
        except sqlite3.Error as error:
            self._seen = None  # застали базу посреди записи — спросить ещё раз на следующем такте
            return self._withhold(target, f"раскладка {target.path}: {error}")
        self._message, self._published_real = message, True
        count = len(json.loads(message)["tags"])
        return self._say(f"{target.path.name}: {count} меток → {LAYOUT_TOPIC} ({target.why})", "info")

    def _withhold(self, target: Target, reason: str, level: str = "warning") -> Tick:
        """Раскладки у активной карты нет. Издавали раньше — вместо прежней пустая, пока не появится своя."""
        self._message = empty_message(target.name) if self._published_real else None
        outcome = "издаю пустую вместо прежней" if self._published_real else f"{LAYOUT_TOPIC} не издаю"
        return self._say(f"{reason} — {outcome}", level)

    def _say(self, note: str, level: str) -> Tick:
        """Та же строка подряд в журнал не идёт: в съёмке карты база меняется каждую секунду, а итог — тот же."""
        if note == self._said:
            return Tick(self._message)
        self._said = note
        return Tick(self._message, note, level)


def run_tick(
    layout: ActiveLayout, others: int, publish: Callable[[str], None], log: Callable[[str, str], None]
) -> None:
    """Такт узла: ``others`` — сколько ещё издателей у темы (кроме этого узла), ``log(уровень, строка)`` — журнал."""
    tick = layout.tick()
    if tick.note:
        log(tick.level, tick.note)
    if tick.message is None:
        return
    if others > 0:
        if not layout.yielded:
            log("info", f"{LAYOUT_TOPIC} издаёт ещё {others} узел(а) (стенд HIL: сим) — молчу, пока они издают")
            layout.yielded = True
        return
    if layout.yielded:
        log("info", f"других издателей {LAYOUT_TOPIC} больше нет — издаю раскладку снова")
        layout.yielded = False
    publish(tick.message)


def main(argv: Optional[list] = None) -> int:  # pragma: no cover - нужен ROS
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    rclpy.init(args=argv)
    node = Node("ceiling_tags_layout")
    declare = node.declare_parameter
    layout = ActiveLayout(
        state_path=str(declare("maps_state", DEFAULT_STATE).value),
        default_db=str(declare("default_db", DEFAULT_DB).value),
        maps_root=str(declare("maps_root", MAPS_ROOT).value),
        layout_file=str(declare("layout_file", "").value),
    )
    repeat_s = float(declare("repeat_s", 5.0).value)
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(String, LAYOUT_TOPIC, qos)
    log = log_by_level(node.get_logger())

    def tick() -> None:
        run_tick(
            layout,
            max(0, node.count_publishers(LAYOUT_TOPIC) - 1),
            lambda message: publisher.publish(String(data=message)),
            log,
        )

    tick()
    node.create_timer(repeat_s, tick)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        shutdown_rclpy(rclpy)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
