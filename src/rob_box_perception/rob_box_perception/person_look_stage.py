"""Во что одет каждый, кого видит камера, числами: вторая ступень детектора людей (#7610).

Сеть ``repvgg_a0_person_reid_512`` (набор моделей Hailo, MIT) описывает вырезку с человеком 512 числами. Спереди и со
спины они у него близки, у двоих в разной одежде - нет. По ним «иди за мной» узнаёт человека, когда он скрылся, а
вокруг другие (``rob_box_mcp_tools.core.follow_who``).

Считает сам узел детектора, а не свой процесс, как поза: нужен тот самый кадр, на котором нашлись рамки, - так же
ArcFace считает лица в узле лиц (ADR-0112 §4). Пока тему ``people_looks.TOPIC`` никто не слушает, не считает ничего.
Не вышло - люди и предметы видны по-прежнему, а причина один раз в журнале.

Вырезка - рамка детектора, растянутая до входа сети, без полей. Проверено на 242 вырезках PETS09-S2L1. Вблизи робот
видит человека примерно от колен; без нижней трети он похож на себя на 0.73 вместо 0.83, чужой - по-прежнему на 0.4,
а дорисованный серым низ похожести не прибавляет. У закрытого другим вид того, кто впереди, поэтому о нём - ни слова.

На чипе не запускали (01.01.2027); сверено с ``.onnx`` той же сети.
"""

from __future__ import annotations

import time
from typing import Any, Callable, List, Mapping, Optional, Sequence

from rob_box_nav_common import people_looks
from rob_box_nav_common.people_looks import Box, PersonLook
from rob_box_perception.gaze import Frame
from rob_box_perception.hef_session import HefSession

PERSON = "person"
_BOX = ("bbox_cx_px", "bbox_cy_px", "bbox_w_px", "bbox_h_px")

#: Вход сети, пиксели, RGB. Среднее и разброс цвета она вычитает сама.
WIDTH, HEIGHT = 128, 256
#: Мельче - не проверяли, пиксели.
LEAST_WIDTH_PX, LEAST_HEIGHT_PX = 12.0, 40.0
#: Больше людей с кадра не рассматриваем, ближние - первыми: на вектор лица уходит до 25 мс (ADR-0089 §6).
MOST_PEOPLE = 6
#: Закрыта большая часть рамки, чем эта, - вида нет.
HIDDEN = 0.3


class PersonLookStage:
    """Рассматривает людей на кадрах детектора, пока это кому-то нужно."""

    def __init__(
        self,
        session: HefSession,
        needed: Callable[[], bool],
        publish: Callable[[str], None],
        log: Callable[[str], None],
    ) -> None:
        self._session = session
        self._needed = needed
        self._publish = publish
        self._log = log
        self._broken = False

    def warm_up(self) -> None:
        """Открыть модель при запуске: неполадку видно сразу, а первое «иди за мной» её не ждёт."""
        import numpy as np  # noqa: PLC0415 - модуль импортируется и там, где зрения нет

        blank = np.zeros((HEIGHT, WIDTH, 3), np.uint8)
        try:
            self._session.run(blank)
            opened = time.monotonic()
            numbers = self._session.run(blank)[0].size
        except Exception as error:  # noqa: BLE001 - узел работает и без вида людей
            self._trouble(error)
            return
        self._log(f"[вид людей] работает: {numbers} чисел, {1000.0 * (time.monotonic() - opened):.0f} мс на человека")

    def look(self, frame: Frame, observations: Sequence[Mapping[str, Any]]) -> None:
        """Очередной кадр детектора и то, что он на нём нашёл."""
        if not self._needed():
            return
        boxes = [tuple(seen[side] for side in _BOX) for seen in observations if seen["class_name"] == PERSON]
        try:
            message = people_looks.payload(frame.stamp, [self._person(frame.rgb, box) for box in in_view(boxes)])
        except Exception as error:  # noqa: BLE001 - без вида робот узнаёт человека по дороге, как раньше
            self._trouble(error)
            return
        if self._broken:
            self._log("[вид людей] снова считается")
        self._broken = False
        self._publish(message)

    def _person(self, rgb: Any, box: Box) -> PersonLook:
        # flatten - копия: таблица у модели одна на всех, следующий человек её перепишет
        return PersonLook(box, self._session.run(cut_out(rgb, box))[0].flatten())

    def _trouble(self, error: Exception) -> None:
        if not self._broken:
            self._log(f"[вид людей] не считается: {error}")
        self._broken = True


def in_view(boxes: Sequence[Box]) -> List[Box]:
    """Кого видно хорошо: не мелких и не закрытых теми, кто ближе. Ближние - первыми.

    Пол у всех один, поэтому ближе тот, чья рамка кончается ниже; ноги обоих за краем кадра - тот, кто выше ростом в
    кадре.
    """
    near_first = sorted(boxes, key=lambda box: (box[1] + box[3] / 2.0, box[3]), reverse=True)
    return [
        box
        for place, box in enumerate(near_first)
        if box[2] >= LEAST_WIDTH_PX
        and box[3] >= LEAST_HEIGHT_PX
        and all(_covered(box, nearer) <= HIDDEN for nearer in near_first[:place])
    ][:MOST_PEOPLE]


def _covered(box: Box, nearer: Box) -> float:
    """Какую часть рамки ``box`` закрывает рамка ``nearer``."""
    across, down = (
        min(box[axis] + box[axis + 2] / 2.0, nearer[axis] + nearer[axis + 2] / 2.0)
        - max(box[axis] - box[axis + 2] / 2.0, nearer[axis] - nearer[axis + 2] / 2.0)
        for axis in (0, 1)
    )
    return max(0.0, across) * max(0.0, down) / (box[2] * box[3])


def cut_out(rgb: Any, box: Box) -> Any:
    """Вырезка с человеком, растянутая до входа сети."""
    import cv2  # noqa: PLC0415 - модуль импортируется и там, где зрения нет

    height, width = rgb.shape[:2]
    cx, cy, wide, high = box
    left, right = (min(max(round(cx + side * wide / 2.0), 0), width) for side in (-1, 1))
    top, bottom = (min(max(round(cy + side * high / 2.0), 0), height) for side in (-1, 1))
    return cv2.resize(rgb[top:bottom, left:right], (WIDTH, HEIGHT), interpolation=cv2.INTER_LINEAR)


def attach(node: Any, hef_path: str) -> Optional[PersonLookStage]:
    """Подключить к узлу детектора. Файл модели не указан - выключено, ``None``."""
    if not hef_path:
        return None
    from std_msgs.msg import String  # noqa: PLC0415 - модуль без ROS на импорте

    topic = node.create_publisher(String, people_looks.TOPIC, 5)
    log = node.get_logger().info
    log(f"[вид людей] {hef_path} → {people_looks.TOPIC}, пока слушают")
    stage = PersonLookStage(
        HefSession(hef_path),
        needed=lambda: topic.get_subscription_count() > 0,
        publish=lambda text: topic.publish(String(data=text)),
        log=log,
    )
    stage.warm_up()
    return stage
