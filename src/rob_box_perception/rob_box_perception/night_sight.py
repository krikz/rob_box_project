"""Ночное зрение: что узлы зрения делают иначе, когда темно (#7610).

Мерили 01.01.2027 теми же сетями, что на роботе, на настоящих тёмных снимках:
``docs/research/2027-01-01-night-sight.md``. Осветлений пробовали семь, от гаммы до ``zero_dce`` из набора Hailo; сеть
не лучше гаммы, и на чипе ей делать нечего.

* **Лица ищем на осветлённом кадре** (:func:`lifted`). ``retinaface`` учили на светлых снимках: в темноте он находит 45
  лиц из 100, на осветлённом кадре - 72.
* **Уверенное лицо на чёрном месте кадра - лицо** (:data:`SURE_FACE`). Неуверенное там бывает выдумкой, и узел о нём
  молчит (#3780), но вместе с выдумками молчал и о людях: из 100 лиц в темноте называл 19. С осветлением и этим
  правилом - 66, а на 374 тёмных снимках без людей лиц назвал столько же, сколько прежде: кошки, собаки, куклы и бюст.
* **Людей и вещи ищем на кадре как есть:** ``yolov8n`` на осветлённом видит хуже. Но в темноте он не уверен в себе, и
  верим мы ему там с :data:`DARK_PERSON` (:func:`believed`): людей 60 из 100 вместо 50.

Чьё это лицо, осветление не говорит: вектор строится по исходному кадру, и слишком тёмное лицо, как и раньше, остаётся
без имени.

Включает ``NIGHT_SIGHT=true`` в ``docker/vision/.env``. Насколько темно, сводка узла лиц пишет раз в минуту и без этого.
"""

from __future__ import annotations

import math
from typing import Any, Dict, Iterable, List, Mapping

SWITCH = "NIGHT_SIGHT"

#: Средняя яркость кадра, доля белого: темнее - темно. Комната без верхнего света, коридор ночью.
DARK = 0.12
#: С какой уверенности человек в темноте - человек. На свету - с порога узла, 0.5.
DARK_PERSON = 0.35
#: С какой уверенности лицо на чёрном месте кадра - лицо.
SURE_FACE = 0.9

#: До такой средней яркости поднимаем тёмный кадр, когда ищем лица; светлее - не трогаем, дневные кадры ярче.
TARGET = 0.2
#: Сильнее не тянем: степень гаммы не меньше этой, дальше растёт один шум.
STRONGEST = 0.35
#: Средняя яркость чёрного кадра: логарифму нужен не ноль.
_BLACK = 0.004


def enabled(env: Mapping[str, str]) -> bool:
    """Включены ли правила темноты."""
    return env.get(SWITCH, "").strip().lower() == "true"


def brightness(rgb: Any) -> float:
    """Средняя яркость кадра, доля белого; хватает каждой восьмой точки."""
    return float(rgb[::8, ::8].mean()) / 255.0


def lifted(rgb: Any) -> Any:
    """Кадр, на котором искать лица: тёмный - осветлённый, светлый - он сам."""
    light = max(_BLACK, brightness(rgb))
    if light >= TARGET:
        return rgb
    import cv2  # noqa: PLC0415 - модуль импортируется и там, где зрения нет
    import numpy as np  # noqa: PLC0415

    power = max(STRONGEST, math.log(TARGET) / math.log(light))
    return cv2.LUT(rgb, np.round(255.0 * (np.arange(256) / 255.0) ** power).astype(np.uint8))


def believed(events: Iterable[Dict[str, Any]], least: float, light: float) -> List[Dict[str, Any]]:
    """Находки детектора, которым верим: уверенность от ``least``, а у человека в темноте - и от :data:`DARK_PERSON`.
    ``light`` - яркость кадра (:func:`brightness`)."""
    person = min(least, DARK_PERSON) if light < DARK else least
    return [
        event
        for event in events
        if float(event.get("confidence", 0.0)) >= (person if event.get("class_name") == "person" else least)
    ]
