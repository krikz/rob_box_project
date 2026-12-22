"""Издатель раскладки меток потолка (#6760): ``/ceiling_tags/layout`` на роботе — раскладка АКТИВНОЙ карты.

В симе раскладку издаёт ``rob_box_sim.ceiling_tags_layout`` из файла мира. На роботе файл снимает сам робот
(``ceiling_tags_survey_node``, ``docs/runbooks/ceiling-tags-survey.md``) в кадре ``map`` своей карты и кладёт рядом
с базой: ``/maps/place-a.db`` → ``/maps/place-a.tags.json``, ``/maps/place-a/rtabmap.db`` →
``/maps/place-a/rtabmap.tags.json``. Эта нода отдаёт его консоли и шлему (#5888) и ``ceiling_relocalization_node``
(#5896) так же, как сим: защёлкнутая строка ``std_msgs/String``, повтор раз в ``repeat_s`` (5 с).

Какая база активна — правило ``active_db.py resolve`` (``docker/main/scripts/rtabmap/active_db.py``, хозяин — rtabmap):
путь последней подтверждённой загрузки из ``/maps/.active_db``, а если его нет или базы по нему нет — путь из compose
``/maps/rtabmap.db``. Правило повторено здесь один в один (:func:`resolve_active_db`), тест сверяет с оригиналом.
Каждый такт нода смотрит заново: сменилась карта (``load_database``) или файл раскладки — издаёт новую.

* У активной карты файла раскладки нет — не издаёт ничего. Если раньше издавала раскладку другой карты — один раз
  издаёт пустую (``tags: {}``), чтобы шлем не рисовал метки чужой карты.
* Раскладку издаёт кто-то ещё (стенд HIL: сим из мира) — молчит, пока тот издаёт: на стенде карта и метки — сима.
* ``layout_file`` задан — издаёт только его, за активной картой не следит.

Только чтение: ``/maps`` смонтирован в ``perception`` с ``:ro``.
"""

from __future__ import annotations

import json
import os
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional, Tuple

from rob_box_perception.ceiling_relocalization import parse_layout
from rob_box_perception.ros_exit import shutdown_rclpy

LAYOUT_TOPIC = "/ceiling_tags/layout"
#: Как в ``active_db.py``: файл состояния rtabmap, база из compose и том карт.
DEFAULT_STATE = "/maps/.active_db"
DEFAULT_DB = "/maps/rtabmap.db"
MAPS_ROOT = "/maps"
LAYOUT_SUFFIX = ".tags.json"
_SEGMENT_RE = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_.-]*")


def layout_message(layout: dict) -> str:
    """Раскладка из файла → JSON темы: только кадр ``map``, метки по номеру, без пробелов.

    Кадр не ``map`` или меток нет — ``ValueError``: такую раскладку потребители всё равно отбросят.
    """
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


def is_allowed_db_path(path: object, maps_root: str = MAPS_ROOT) -> bool:
    """``True`` для ``/maps/<имя>.db`` и ``/maps/<каталог>/<имя>.db`` — как ``active_db.is_allowed_db_path``."""
    if not isinstance(path, str) or not path.startswith(maps_root + "/") or not path.endswith(".db"):
        return False
    segments = path[len(maps_root) + 1 :].split("/")
    if not 1 <= len(segments) <= 2:
        return False
    return all(_SEGMENT_RE.fullmatch(segment) and ".." not in segment for segment in segments)


def resolve_active_db(state_path: str, default: str, maps_root: str = MAPS_ROOT) -> Tuple[str, str]:
    """Активная база и причина — один в один ``active_db.resolve`` (сверка — в тесте)."""
    try:
        recorded = Path(state_path).read_text(encoding="utf-8").strip()
    except OSError:
        return default, "файла состояния нет"
    if not recorded:
        return default, "файл состояния пуст"
    if recorded == default:
        return default, "в состоянии та же база"
    if not is_allowed_db_path(recorded, maps_root):
        return default, f"путь из состояния не база на томе карт: {recorded!r}"
    try:
        size = os.path.getsize(recorded) if os.path.isfile(recorded) else 0
    except OSError:
        size = 0
    if size <= 0:
        return default, f"базы из состояния нет на месте: {recorded}"
    return recorded, "база из состояния на месте"


def layout_path_for(db_path: str) -> Path:
    """Файл раскладки рядом с базой: ``…/place-a.db`` → ``…/place-a.tags.json``."""
    path = Path(db_path)
    stem = path.name[: -len(".db")] if path.name.endswith(".db") else path.name
    return path.with_name(stem + LAYOUT_SUFFIX)


def map_name_for(db_path: str, maps_root: str = MAPS_ROOT) -> str:
    """Имя карты для сообщения: путь базы от тома карт без ``.db`` (``place-a/rtabmap``)."""
    name = db_path[len(maps_root) + 1 :] if db_path.startswith(maps_root + "/") else Path(db_path).name
    return name[: -len(".db")] if name.endswith(".db") else name


@dataclass
class Tick:
    """Что делать на такте: ``message`` — издать (``None`` — молчать), ``note`` — строка в журнал (``None`` — нечего)."""

    message: Optional[str]
    note: Optional[str] = None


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
        self._published_real = False
        #: Тему издаёт кто-то ещё (сим на стенде HIL) — молчим.
        self.yielded = False

    def _target(self) -> Tuple[Path, str, str]:
        if self.layout_file:
            return Path(self.layout_file), Path(self.layout_file).stem, "задан файлом"
        db, reason = resolve_active_db(self.state_path, self.default_db, self.maps_root)
        return layout_path_for(db), map_name_for(db, self.maps_root), f"активная карта {db} ({reason})"

    def tick(self) -> Tick:
        path, name, why = self._target()
        try:
            stat = path.stat()
            fingerprint = (str(path), stat.st_mtime_ns, stat.st_size)
        except OSError:
            fingerprint = (str(path), None, None)
        if fingerprint == self._seen:
            return Tick(self._message)
        self._seen = fingerprint
        if fingerprint[1] is None:
            note = f"раскладки {path} нет ({why})"
            if self._published_real:
                self._message = empty_message(name)
                self._published_real = False
                return Tick(self._message, note + " — издаю пустую вместо прежней")
            self._message = None
            return Tick(None, note + f" — {LAYOUT_TOPIC} не издаю")
        try:
            self._message = load_message(path)
        except (OSError, ValueError) as error:
            self._message = empty_message(name) if self._published_real else None
            self._published_real = False
            return Tick(self._message, f"раскладка {path}: {error} — не издаю")
        self._published_real = True
        count = len(json.loads(self._message)["tags"])
        return Tick(self._message, f"{path.name}: {count} меток → {LAYOUT_TOPIC} ({why})")


def run_tick(layout: ActiveLayout, others: int, publish: Callable[[str], None], log: Callable[[str], None]) -> None:
    """Такт узла: ``others`` — сколько ещё издателей у темы (кроме этого узла)."""
    tick = layout.tick()
    if tick.note:
        log(tick.note)
    if tick.message is None:
        return
    if others > 0:
        if not layout.yielded:
            log(f"{LAYOUT_TOPIC} издаёт ещё {others} узел(а) (стенд HIL: сим) — молчу, пока они издают")
            layout.yielded = True
        return
    if layout.yielded:
        log(f"других издателей {LAYOUT_TOPIC} больше нет — издаю раскладку снова")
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

    def tick() -> None:
        run_tick(
            layout,
            max(0, node.count_publishers(LAYOUT_TOPIC) - 1),
            lambda message: publisher.publish(String(data=message)),
            node.get_logger().info,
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
