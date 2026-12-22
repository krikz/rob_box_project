"""Нода съёмки раскладки меток потолка (#6760, #5896). Запускается руками на время проезда под метками.

Ядро — ``rob_box_perception.ceiling_tags_survey`` (отбор кадров, медиана, приёмка метки).

Вход:
  ``/ceiling_camera/apriltag/tf``  tf2_msgs/TFMessage: метки в оптическом кадре потолочной камеры (apriltag_node);
  TF ``base_footprint ← камера`` (URDF) и ``map ← base_footprint`` на штамп кадра — поза rtabmap.
Выход: файл раскладки ``out`` (JSON в формате мира сима, ``"source": "survey"``) — переписывается каждые ``report_s``
и при остановке, и сводка по меткам в журнал. Публикует раскладку не она, а ``ceiling_tags_layout_node``.

Запуск (rtabmap держит позу по карте, робот едет медленно, метки проходят над камерой):
``python3 -m rob_box_perception.ceiling_tags_survey_node --ros-args -p out:=/data/ceiling_tags/<карта>.tags.json``
``-p map_name:=<карта>``. Порядок съёмки — ``docs/runbooks/ceiling-tags-survey.md``.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any, Callable, Iterable, Optional, Tuple

from rob_box_perception.ceiling_relocalization import tag_id_from_frame
from rob_box_perception.ceiling_relocalization_node import Lookup, pose2, stamp_seconds, transform_from_msg
from rob_box_perception.ceiling_tags_survey import CeilingTagSurvey, SurveyConfig
from rob_box_perception.ros_exit import shutdown_rclpy
from rob_box_perception.tag_relocalization import Transform

TAGS_TF_TOPIC = "/ceiling_camera/apriltag/tf"
#: Кадр не взят: позы робота на штамп кадра нет (rtabmap не издал ``map`` или кадр старше буфера TF).
NO_POSE = "no_pose"


class SurveyRunner:
    """Всё, что делает нода, без ROS: кадры меток → съёмка, файл раскладки и сводка.

    ``lookup`` — TF, ``write(текст)`` — файл раскладки, ``log(уровень, строка)`` — журнал узла.
    Кадры: ``frames`` с ключами ``map`` и ``base``.
    """

    def __init__(
        self,
        survey: CeilingTagSurvey,
        frames: dict,
        lookup: Lookup,
        write: Callable[[str], None],
        log: Callable[[str, str], None],
        family: str = "36h11",
        size: Optional[float] = None,
        map_name: str = "",
    ) -> None:
        self.survey = survey
        self.frames = frames
        self.lookup = lookup
        self.write = write
        self.log = log
        self.family = family
        self.size = size
        self.map_name = map_name
        self.camera_in_base: dict = {}

    def on_tags(self, detections: Iterable[Tuple[str, str, Any, Transform]]) -> None:
        """Кадры меток: ``(кадр метки, кадр камеры, штамп, метка в кадре камеры)``."""
        for child, camera, stamp, tag_in_camera in detections:
            tag_id = tag_id_from_frame(child)
            if tag_id is None:
                continue
            camera_in_base = self._camera_in_base(camera)
            if camera_in_base is None:
                continue
            found = self.lookup(self.frames["map"], self.frames["base"], stamp)
            if found is None:
                self.survey.rejected[NO_POSE] = self.survey.rejected.get(NO_POSE, 0) + 1
                continue
            self.survey.observe(stamp_seconds(stamp), tag_id, tag_in_camera, camera_in_base, pose2(found[0]))

    def _camera_in_base(self, camera: str) -> Optional[Transform]:
        """Камера в корпусе — из URDF, не меняется: спрашивается один раз."""
        if camera not in self.camera_in_base:
            found = self.lookup(self.frames["base"], camera, None)
            if found is None:
                return None
            self.camera_in_base[camera] = found[0]
        return self.camera_in_base[camera]

    def flush(self) -> dict:
        """Файл раскладки из того, что снято, и сводка в журнал. Возвращает раскладку."""
        layout = self.survey.layout(self.family, self.size, self.map_name)
        self.write(json.dumps(layout, ensure_ascii=False, indent=1) + "\n")
        lines = self.survey.report() or ["меток потолка пока не видно"]
        self.log("info", f"раскладка: {len(layout['tags'])} меток взято; " + "; ".join(lines))
        return layout


def write_atomically(path: Path, text: str) -> None:
    """Файл целиком или прежний: остановка посреди записи не оставит половину JSON."""
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(text, encoding="utf-8")
    os.replace(temporary, path)


def _config(declare: Callable[[str, Any], Any]) -> SurveyConfig:
    defaults = SurveyConfig()
    return SurveyConfig(
        max_off_axis_deg=float(declare("max_off_axis_deg", defaults.max_off_axis_deg).value),
        max_turn_rate=float(declare("max_turn_rate", defaults.max_turn_rate).value),
        max_speed_mps=float(declare("max_speed_mps", defaults.max_speed_mps).value),
        rate_window_s=float(declare("rate_window_s", defaults.rate_window_s).value),
        min_frames=int(declare("min_frames", defaults.min_frames).value),
        max_spread_m=float(declare("max_spread_m", defaults.max_spread_m).value),
    )


def main(argv: Optional[list] = None) -> int:  # pragma: no cover - нужен ROS
    import rclpy
    from rclpy.duration import Duration
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.time import Time
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformListener

    rclpy.init(args=argv)
    node = Node("ceiling_tags_survey")
    declare = node.declare_parameter
    out = str(declare("out", "").value)
    if not out:
        node.get_logger().error("нужен параметр out: куда писать раскладку (…/<карта>.tags.json)")
        node.destroy_node()
        shutdown_rclpy(rclpy)
        return 2
    buffer = Buffer(cache_time=Duration(seconds=10.0))
    TransformListener(buffer, node)

    def lookup(parent: str, child: str, stamp: Any):
        when = Time() if stamp is None else Time.from_msg(stamp)
        try:
            found = buffer.lookup_transform(parent, child, when, timeout=Duration(seconds=0.1))
        except Exception:  # noqa: BLE001 - нет трансформа = нет наблюдения
            return None
        return transform_from_msg(found.transform), found.header.stamp

    def log(level: str, line: str) -> None:
        # rclpy держит важность за строкой вызова и на другую бросает ValueError: у каждой важности свой вызов.
        if level == "warning":
            node.get_logger().warning(line)
        else:
            node.get_logger().info(line)

    size = float(declare("size", 0.119).value)
    runner = SurveyRunner(
        CeilingTagSurvey(_config(declare)),
        {
            "map": str(declare("map_frame", "map").value),
            "base": str(declare("base_frame", "base_footprint").value),
        },
        lookup,
        lambda text: write_atomically(Path(out), text),
        log,
        family=str(declare("family", "36h11").value),
        size=size if size > 0.0 else None,
        map_name=str(declare("map_name", "").value),
    )

    def on_tags(msg: TFMessage) -> None:
        runner.on_tags(
            (t.child_frame_id, t.header.frame_id, t.header.stamp, transform_from_msg(t.transform))
            for t in msg.transforms
        )

    node.create_subscription(TFMessage, str(declare("tags_topic", TAGS_TF_TOPIC).value), on_tags, 10)
    node.create_timer(float(declare("report_s", 10.0).value), runner.flush)
    node.get_logger().info(f"съёмка меток потолка: {TAGS_TF_TOPIC} → {out}; остановка — Ctrl-C (файл допишется)")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Контекст уже закрыт сигналом: журнал узла в /rosout не уйдёт — последняя сводка в stdout.
        runner.log = lambda _level, line: print(f"[ceiling_tags_survey] {line}", flush=True)
        runner.flush()
        node.destroy_node()
        shutdown_rclpy(rclpy)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
