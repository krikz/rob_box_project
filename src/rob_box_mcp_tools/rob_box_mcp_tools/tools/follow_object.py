#!/usr/bin/env python3
"""follow_object.py - тул ``follow_object``: ехать за предметом (мяч, мишка, бутылка, собака…), пока не скажут
«стой» или предмет не пропадёт из кадра (#6074).

Слово владельца 16.12.2026 17:14Z: «не только за мячом, за объектом в общем». Едет так же, как ``follow_person``
(#6036): одна цель ``NavigateToPose`` с деревом ``follow_person.xml``, цели 4 раза в секунду в ``goal_update``,
удержание по положению (``core.follow``), пропал и не нашёлся - стоп, «стой» - ``stopped``. Отличия:

* за чем - класс детектора по слову человека в любом падеже (``core.objects.object_for``: «за мячом» - ``sports ball``);
* где - точка наблюдения по глубине: vision-hailo считает её предметам слежения (``OBSERVATION_CLASSES``, #6074); без
  глубины - по видимому размеру предмета (``core.objects.distance_by_size``). Лидар предмету не помощник: мяч в руке
  выше его плоскости, мяч на полу - ниже.

Ядро диалога знает тул с 0.7.114 (класс ``action.motion``, обещание по окну старта, фразы исхода по падежам
предмета, ``kn.FOLLOW_OBJECT_*``): модель его видит, mcp_server регистрирует - как ``follow_person`` с 0.7.105.
"""

from __future__ import annotations

from typing import Any, List, Optional

from rob_box_dialog import knowledge as kn

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from ..core import approach as ap
from ..core import follow as fl
from ..core import objects
from ..map_pose import BASE_FRAME
from . import approach as approach_tools
from .follow import FollowPersonTool
from .navigation import _lock_refusal, _pose_failure, _with_target

#: Отказы до старта (поле ``outcome``) - контракт с ядром диалога (``kn.FOLLOW_OBJECT_TOOL_PHRASES`` строит фразы);
#: камера молчит и «не понять, как далеко» - общие с подъездом (``kn.APPROACH_*``).
OBJECT_UNKNOWN = kn.FOLLOW_OBJECT_UNKNOWN
OBJECT_NOT_IN_VIEW = kn.FOLLOW_OBJECT_NOT_IN_VIEW
#: Поля данных: что это словами (первое имя предмета, именительный), класс детектора и то же имя в творительном
#: («еду за мячом») и винительном («потерял мяч») падежах - для фраз ядра.
OBJECT_FIELD = "object"
OBJECT_CLASS_FIELD = "object_class"
OBJECT_INSTRUMENTAL_FIELD = kn.FOLLOW_OBJECT_INS_FIELD
OBJECT_ACCUSATIVE_FIELD = kn.FOLLOW_OBJECT_ACC_FIELD
#: Предмет словами, когда слово не узнано.
OBJECT_WORD = "предмет"

#: ``вид -> (ошибка для журнала, подсказка модели)``; ``{target}`` - предмет словами.
OBJECT_FAILURES = {
    OBJECT_UNKNOWN: ("Такого предмета робот не знает", "Не знаю, как выглядит {target}: умею ехать за {known}"),
    OBJECT_NOT_IN_VIEW: ("Предмета нет в кадре передней камеры", "Не вижу перед собой: {target}"),
    kn.APPROACH_VISION_SILENT: (
        "Зрение молчит: за окно ни наблюдений, ни пустых кадров", "Камера сейчас ничего не присылает"
    ),
    kn.APPROACH_NO_RANGE: ("Нет ни глубины, ни размера в кадре", "Вижу {target}, но не понимаю, как далеко"),
}


def _object_failure(kind: str, target: str, **extra: Any) -> MCPToolResult:
    error, message = OBJECT_FAILURES[kind]
    data = {kn.NAV_OUTCOME_FIELD: kind, "reason": kind, kn.NAV_TARGET_FIELD: target, OBJECT_FIELD: target, **extra}
    known = ", ".join(objects.known_words())
    return MCPToolResult(success=False, error=error, message=message.format(target=target, known=known), data=data)


class FollowObjectTool(FollowPersonTool, MCPTool):
    """Ехать за предметом в кадре передней камеры, держа дистанцию, пока не скажут «стой» или он не пропадёт.

    Цель Nav2, шаг слежения и концы - от ``follow_person`` (наследование). ``MCPTool`` в базах и свойства каталога в
    теле класса - для генератора каталога (tools/gen_tool_catalog.py читает исходник, наследованное он не видит).
    """

    event_source = "action:/navigate_to_pose"
    by_clothes = False
    _object: Optional[objects.FollowObject] = None

    @property
    def name(self) -> str:
        return "follow_object"

    @property
    def llm_visible(self) -> bool:
        # Ядро 0.7.114 знает тул: класс, срез по «езжай за мячом», обещание и фразы исхода (#6074)
        return True

    @property
    def description(self) -> str:
        return (
            "Ехать за предметом, который робот видит передней камерой, держа дистанцию, пока не скажут «стой» или "
            "предмет не пропадёт из кадра. Звать на «езжай за мячом», «следуй за мишкой», «за собакой». "
            "what - что это: мяч, мишка, бутылка, кружка, рюкзак, сумка, чемодан, зонт, телефон, книга, фрисби, змей, "
            "ракетка, скейт, собака, кошка. За человеком - follow_person."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="what",
                type="string",
                description="Что за предмет, одним словом в именительном падеже: «мяч», «мишка», «собака».",
                required=True,
            ),
            # Числа - литералами: каталог тулов строится разбором исходника; равенство константам - тест #6074.
            MCPToolParameter(
                name="distance",
                type="number",
                description="На каком расстоянии держаться за предметом, м (по умолчанию 1.2).",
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

    def execute(self, what: str, distance: float = ap.STOP_DISTANCE_M) -> MCPToolResult:
        item = objects.object_for(what)
        target = item.names[0] if item is not None else ((what or "").strip() or OBJECT_WORD)
        if item is None:
            return _object_failure(OBJECT_UNKNOWN, target, known=list(objects.known_words()))
        self._object = item
        stop_m = ap.clamp_stop_distance(distance)
        self.log_info(f"Слежение за предметом: {target} ({item.class_name}), дистанция {stop_m:.1f} м")
        fields = {
            OBJECT_FIELD: target,
            OBJECT_CLASS_FIELD: item.class_name,
            OBJECT_INSTRUMENTAL_FIELD: item.instrumental,
            OBJECT_ACCUSATIVE_FIELD: item.accusative,
        }
        refusal = _lock_refusal(self, f"Слежение ({target}) не начато")
        if refusal is not None:
            return _with_target(refusal, target, **fields)
        found = self._find_object(target)
        if isinstance(found, MCPToolResult):
            # Предмет узнан - падежи и в отказе: «Не вижу мишку перед собой.» (фраза ядра по ``object_acc``).
            return _with_target(found, target, **fields)
        pose, point, sighting = found
        feed = self._open_feed()
        try:
            result = self._follow(feed, pose, fl.Track(point, sighting.stamp, self._clock()), stop_m, target)
        finally:
            feed.close()
        feed_counts = getattr(feed, "counts", None)
        if feed_counts is not None and result.data is not None:
            result.data.setdefault("follow_counts", {}).update(dict(feed_counts))
        # Подсказки ``follow_person`` написаны про человека: «еду за <кем>» - творительный, «пропал» - предмет.
        result.message = (result.message or "").replace(f"за {target}", f"за {item.instrumental}")
        if result.error:
            result.error = result.error.replace("Человек пропал", "Предмет пропал", 1)
        return _with_target(result, target, **fields)

    def _wanted(self, sighting: ap.Sighting) -> bool:
        item = self._object
        return item is not None and sighting.class_name == item.class_name and sighting.source in ap.FRONT_SOURCES

    def _find_object(self, target: str):
        """``(поза робота, точка предмета в карте, наблюдение)`` или отказ: ближайший предмет этого класса в кадре."""
        sightings, heard = self._sensors.observations(approach_tools.LOOK_S)
        found = ap.fresh([s for s in sightings if self._wanted(s)])
        if not found:
            if not heard:
                return _object_failure(kn.APPROACH_VISION_SILENT, target)
            return _object_failure(OBJECT_NOT_IN_VIEW, target, seen=sorted({s.class_name for s in sightings}))
        measured = [s for s in found if s.base_range is not None]
        if measured:
            sighting = min(measured, key=lambda s: s.base_range)
        else:
            sighting = max(found, key=lambda s: s.bbox[2] * s.bbox[3])
        pose = self._pose_source()
        if not pose.ok:
            return _with_target(_pose_failure(pose, "Не поехал: не знаю, где стою на карте"), target)
        camera = self._camera_intrinsics()
        frames = self._sensors.transforms(BASE_FRAME, (sighting.frame_id,)) if sighting.base is None else {}
        point = self._object_point(sighting, camera, frames.get(sighting.frame_id), (pose.x, pose.y), pose.theta or 0.0)
        if point is None:
            return _object_failure(kn.APPROACH_NO_RANGE, target)
        return pose, point, sighting

    def _point_of(self, feed, sighting: ap.Sighting, others, robot, yaw) -> Optional[ap.Vec2]:
        """Точка предмета в карте на шаге слежения: глубина, иначе видимый размер."""
        camera_tf = feed.static(sighting.frame_id) if sighting.map is None and sighting.base is None else None
        return self._object_point(sighting, self._camera_intrinsics(), camera_tf, robot, yaw)

    def _object_point(self, sighting: ap.Sighting, camera: Optional[ap.Intrinsics], camera_tf, robot: ap.Vec2,
                      yaw: float) -> Optional[ap.Vec2]:
        if sighting.map is not None:
            return sighting.map[0], sighting.map[1]
        if sighting.base is not None:
            return ap.base_to_map((sighting.base[0], sighting.base[1]), robot, yaw)
        item = self._object
        if camera is None or camera_tf is None or item is None:
            return None
        distance = objects.distance_by_size(sighting, camera, item.size_m)
        if distance is None:
            return None
        bearing = ap.bbox_bearing(sighting, camera, camera_tf)
        return ap.base_to_map(ap.point_on_bearing(bearing, distance), robot, yaw)
