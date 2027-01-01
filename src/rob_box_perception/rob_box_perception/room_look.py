"""room_look.py - взгляд на комнату на обходе: открыто ли окно, горит ли свет, нет ли воды на полу и что где лежит. Без ROS.

Вопросы и осветление - из пробы 30.12.2026 на 63 снимках (docs/research/2026-12-30-what-a-patrol-notices.md): окна 15 из
16 и ни одной тревоги зря, свет 25 из 25, вода 9 из 11. Модель - та же, что отвечает на «понаблюдай». Вещи перечисляет та,
что читает надписи, - для «где мой рюкзак?» (docs/research/2027-01-01-where-are-my-things.md).

Снимок берётся за секунду, а модель думает шесть - за это время робот уже повернулся к следующей стене. Поэтому взгляд из двух
частей: :meth:`RoomLook.shoot` - кадр, :meth:`RoomLook.judge` - что на нём.
"""

from __future__ import annotations

import json
import re
import time
from concurrent.futures import ThreadPoolExecutor
from typing import Any, Callable, Dict, List, Optional

from .observe import encode_crop
from .observe_runner import REASON_BUDGET, REASON_NO_MODEL, Archive, Describe
from .read_text import REASON_BAD_ANSWER, REASON_MODEL_FAILED, View, collect_views, sharpness

#: Темы (``std_msgs/String``, JSON): запрос ``{"request_id", "who"}``; на него два ответа - «снял», с тем же номером, и что
#: увидел, с номером и :data:`ANSWER_SUFFIX`.
REQUEST_TOPIC = "/perception/room/request"
RESULT_TOPIC = "/perception/room/result"
ANSWER_SUFFIX = "/answer"

YES, NO, NOT_VISIBLE = "yes", "no", "not_visible"
QUESTIONS: Dict[str, str] = {
    "window": (
        "Открыто ли хоть одно окно: створка распахнута или приоткрыта. Окна закрыты - no, окон не видно - not_visible."
    ),
    "water": (
        "Есть ли на полу вода: лужа, потоп, мокрая грязь. Блеск чистого сухого пола и отражения ламп в нём - не вода. "
        "Пола не видно - not_visible."
    ),
    "light": "Горит ли в помещении хоть одна лампа. Светло только из окон - no.",
}
PROMPT = "Ты робот, ночью обходишь здание. На снимке помещение. Ответь на вопросы честно, не угадывай.\n" + "\n".join(
    f"{name}: {words}" for name, words in QUESTIONS.items()
)
SCHEMA: Dict[str, Any] = {name: " | ".join((YES, NO, NOT_VISIBLE)) for name in QUESTIONS}

#: Вещи примером не называть: были в вопросе ключи - и модель видела их на каждом седьмом снимке, где их нет.
THINGS_PROMPT = (
    "Это кадр с камеры робота. Он запоминает, что где лежит, чтобы потом ответить хозяину «где моя вещь». Перечисли вещи, "
    "которые можно взять в руки и унести: одежда, обувь, сумки, инструмент, коробки, посуда, книги, игрушки, техника и "
    "мелочь. Мебель, то, что стоит на месте, еду, людей и то, что на людях надето, не называй. "
    "name - что это, одно-два слова в именительном падеже; look - цвет и примета, до четырёх слов; place - где лежит, до "
    "шести слов. Мелкое тоже смотри внимательно, но не выдумывай: не разобрал - не пиши. Ничего такого нет - пустой список."
)
THINGS_FIELDS = ("name", "look", "place")
THINGS_SCHEMA: Dict[str, Any] = {"things": [dict.fromkeys(THINGS_FIELDS, "string")]}
#: Вещей с одного снимка и знаков в каждом слове о вещи - не больше.
THINGS_MAX, WORD_MAX = 40, 60

FRAME_SIDE = 1280
#: Модель не ответила в срок или ответила не по схеме - спросить ещё раз: робот уже едет дальше, время есть. Живая проба
#: 30.12.2026: сорвался один ответ из 13, а в комнате их шесть.
TRIES = 2
#: Свой потолок запросов в час: круг - двенадцать, обход восьми комнат - сотня, а у наблюдения на всё - 60.
ENV_MAX_PER_HOUR = "PATROL_VLM_MAX_PER_HOUR"
DEFAULT_MAX_PER_HOUR = 150
#: Самые светлые точки кадра ярче этого (из 255) - осветлять незачем.
BRIGHT_ENOUGH = 100.0


def brightened(rgb: Any) -> Any:
    """Тёмный кадр светлее и без зерна, светлый - как есть: в темноте модель не видит и горящей лампы (9 из 25), а на
    осветлённом кадре видит (24 из 25). На Raspberry Pi 5 - 0,15 с."""
    import cv2  # noqa: PLC0415 - тяжёлая зависимость, есть в образе узла
    import numpy as np  # noqa: PLC0415

    smooth = cv2.bilateralFilter(cv2.GaussianBlur(rgb, (3, 3), 0), 5, 14, 3).astype(np.float32)
    top = float(np.percentile(smooth.max(axis=2), 99.0))
    if top >= BRIGHT_ENOUGH:
        return rgb
    return (255.0 * (smooth / max(8.0, top)).clip(0.0, 1.0) ** 0.8).astype(np.uint8)


def parse_answers(said: str) -> Optional[Dict[str, str]]:
    """Ответ модели по каждому вопросу; чего не сказала или сказала не по схеме - не видно. Не JSON - ``None``."""
    found = re.search(r"\{.*\}", str(said), re.S)
    try:
        answers = json.loads(found.group(0)) if found else None
    except ValueError:
        answers = None
    if not isinstance(answers, dict):
        return None
    return {name: answers[name] if answers.get(name) in (YES, NO) else NOT_VISIBLE for name in QUESTIONS}


def parse_things(said: str) -> List[Dict[str, str]]:
    """Что лежит на снимке: ``name``, ``look``, ``place``. Без имени - мимо, не JSON - пусто."""
    found = re.search(r"\{.*\}", str(said), re.S)
    try:
        listed = json.loads(found.group(0))["things"] if found else []
    except (ValueError, KeyError):
        return []
    rows = [one for one in listed if isinstance(one, dict) and one.get("name")] if isinstance(listed, list) else []
    return [{field: str(one.get(field) or "").strip()[:WORD_MAX] for field in THINGS_FIELDS} for one in rows[:THINGS_MAX]]


class RoomLook:
    """Один взгляд: самый резкий кадр за секунду и ответ модели по нему."""

    def __init__(
        self,
        view: Callable[[], Optional[View]],
        describe: Optional[Describe],
        budget: Any,
        enumerate_things: Optional[Describe] = None,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
        wall: Callable[[], float] = time.time,
        log: Callable[[str], None] = print,
    ) -> None:
        self._view = view
        self._describe = describe
        self._enumerate_things = enumerate_things
        self._budget = budget
        self._clock = clock
        self._sleep = sleep
        self._wall = wall
        self._log = log

    def shoot(self) -> Optional[bytes]:
        """JPEG комнаты; камера молчит - ``None``."""
        views = collect_views(self._view, self._clock, self._sleep)
        if not views:
            return None
        sharpest = max(views, key=lambda view: sharpness(view.rgb))
        return encode_crop(brightened(sharpest.rgb), None, max_side=FRAME_SIDE)

    def judge(self, jpeg: bytes, archive: Optional[Archive]) -> Dict[str, Any]:
        """Что на снимке: ``answers`` - или причина, почему неизвестно - и ``things``. Снимок остаётся в архиве наблюдений."""
        with ThreadPoolExecutor(max_workers=1) as aside:
            things = aside.submit(self._things, jpeg)
            result = {**self._ask(jpeg), "things": things.result()}
        if archive is not None:
            result["id"] = archive.dir.name
            result["mosaic"] = archive.save("room.jpg", jpeg)  # под этим именем его отдаёт хозяину ``clip_reply``
            archive.close(result)
        return result

    def _things(self, jpeg: bytes) -> List[Dict[str, str]]:
        """Что лежит в комнате. Не узнал - пусто: обход идёт ради окон и света."""
        if self._enumerate_things is None or not self._budget.try_acquire(self._wall()):
            return []
        try:
            things = parse_things(self._enumerate_things(jpeg, THINGS_PROMPT, THINGS_SCHEMA))
        except Exception as error:  # noqa: BLE001 - сеть или модель упали: вещей с этого снимка не будет
            self._log(f"комната: вещей не перечислил: {type(error).__name__}: {str(error)[:200]}")
            return []
        self._log(f"комната: вещей {len(things)}")
        return things

    def _ask(self, jpeg: bytes) -> Dict[str, Any]:
        if self._describe is None:
            return {"ok": False, "reason": REASON_NO_MODEL}
        said: Dict[str, Any] = {}
        for _ in range(TRIES):
            if not self._budget.try_acquire(self._wall()):
                return {"ok": False, "reason": REASON_BUDGET}
            said = self._ask_once(self._describe, jpeg)
            if said["ok"]:
                break
        return said

    def _ask_once(self, describe: Describe, jpeg: bytes) -> Dict[str, Any]:
        started = self._clock()
        try:
            said = describe(jpeg, PROMPT, SCHEMA)
        except Exception as error:  # noqa: BLE001 - сеть или модель упали: причина в журнал, обход идёт дальше
            self._log(f"комната: модель не ответила: {type(error).__name__}: {str(error)[:200]}")
            return {"ok": False, "reason": REASON_MODEL_FAILED}
        answers = parse_answers(said)
        self._log(f"комната: {answers or 'ответ не по схеме'}, {self._clock() - started:.0f} с")
        if answers is None:
            return {"ok": False, "reason": REASON_BAD_ANSWER}
        return {"ok": True, "reason": "", "answers": answers}
