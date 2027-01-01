"""Лицо, которое не шелохнётся, - портрет, а не человек (#7610).

1 января 2027, через десять секунд после выкатки, робот сказал в пустой дом: «Давно тебя не видел. Добрый вечер». У двери мастерской
висел чехол с напечатанным лицом. Детектор честно нашёл лицо, узнавание честно дало ему имя, и робот пятые сутки считал его человеком: 72 часа
«встреч» в журнале, ни одной ночи сна, «рядом кто-то есть» для уха и для отложенных дел.

Чем портрет выдаёт себя: он не дышит. Человек за десять минут хоть раз сдвинет голову на десятую долю её ширины - это полтора сантиметра, - а
рамка чехла за четверть часа, 1800 кадров, гуляла не дальше 0,038 своей ширины. Поэтому место, где лицо стоит не шелохнувшись
:data:`STILL_S`, - место портрета, и всё, что видно ровно там, - портрет: наружу он идёт событием :data:`PORTRAIT`, а не ``face``. Для тех, кто
слушает зрение, это предмет: с ним не здороваются, за ним не следят глазами, при нём спят.

Место портрета помнят сутки: в темноте лица не видно, мимо него ходят, узел перезапускают. Поэтому оно лежит и в файле - без лица, одни числа.
Сел человек и задремал - сойдёт за портрет, пока не шевельнётся: шевельнулся - он уже не там, где был.

Чистый модуль: кадры и часы - от узла (``vision_face_node``).
"""

from __future__ import annotations

import json
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Tuple

from rob_box_perception.utils.atomic_file import write_atomically

#: Тип события и класс портрета в ``VisionEvent``.
PORTRAIT = 'portrait'
#: Не шелохнулось столько - портрет, с. Столько помнят место лица, которого не видно, и место портрета.
STILL_S, GONE_S, KEPT_S = 600.0, 60.0, 86400.0
#: «Ровно там» - середина не дальше такой доли рамки, а сама рамка не больше и не меньше во столько раз.
AWAY, RESIZED = 0.1, 1.15
#: Место портрета, который всё ещё висит, освежают в файле не чаще, с.
SAVE_S = 3600.0

Face = Dict[str, Any]


@dataclass
class _Spot:
    """Место лица в кадре, в долях кадра: с какой секунды оно там и когда его видели. ``portrait`` - уже ясно, что это портрет."""

    cx: float
    cy: float
    w: float
    h: float
    since: float
    seen: float
    portrait: bool = False

    def off(self, face: Face) -> float:
        """Насколько лицо мимо этого места, доли рамки; другого размера - бесконечность."""
        wide, tall = face['bbox_w'] / self.w, face['bbox_h'] / self.h
        if not (1.0 / RESIZED <= wide <= RESIZED and 1.0 / RESIZED <= tall <= RESIZED):
            return float('inf')
        return max(abs(face['bbox_cx'] - self.cx) / self.w, abs(face['bbox_cy'] - self.cy) / self.h)


class PortraitWatch:
    """Помнит, где в кадре стоят лица, и отделяет портреты от людей.

    ``path`` - файл с местами портретов; ``None`` - помнить только до перезапуска.
    """

    def __init__(
        self,
        path: Optional[Path] = None,
        log: Callable[[str], None] = lambda line: None,
        clock: Callable[[], float] = time.monotonic,
        wall: Callable[[], float] = time.time,
    ) -> None:
        self._path, self._log, self._clock, self._wall = path, log, clock, wall
        self._spots: List[_Spot] = self._load()
        self._saved = clock()
        #: Сколько портретов было в последнем кадре - для сводки узла.
        self.count = 0

    def split(self, faces: List[Face]) -> Tuple[List[Face], List[Face]]:
        """Лица одного кадра: живые - как были - и портреты, уже под своим именем."""
        now = self._clock()
        self._spots = [spot for spot in self._spots if now - spot.seen <= (KEPT_S if spot.portrait else GONE_S)]
        free, alive, portraits = list(self._spots), [], []
        for face in faces:
            if face.get('event_type') == 'face' and min(face['bbox_w'], face['bbox_h']) > 0.0 and self._still(face, free, now):
                portraits.append(dict(face, event_type=PORTRAIT, class_name=PORTRAIT))
            else:
                alive.append(face)
        self.count = len(portraits)
        if portraits and now - self._saved >= SAVE_S:
            self._save(now)
        return alive, portraits

    def _still(self, face: Face, free: List[_Spot], now: float) -> bool:
        """На месте ли это портрета. Своё место лицо находит среди ``free`` и занимает его; нет такого - место новое."""
        spot = min(free, key=lambda one: one.off(face), default=None)
        if spot is None or spot.off(face) > AWAY:
            self._spots.append(_Spot(face['bbox_cx'], face['bbox_cy'], face['bbox_w'], face['bbox_h'], now, now))
            return False
        free.remove(spot)
        spot.seen = now
        if not spot.portrait and now - spot.since >= STILL_S:
            spot.portrait = True
            self._log(
                f'🖼 лицо не шелохнулось {STILL_S / 60:.0f} мин - это портрет, не человек: '
                f'{spot.cx:.2f}x{spot.cy:.2f} кадра, ширина {spot.w:.2f}'
            )
            self._save(now)
        return spot.portrait

    def _load(self) -> List[_Spot]:
        """Портреты из файла, которые видели не раньше суток назад. Файла нет или он испорчен - начать заново."""
        if self._path is None:
            return []
        try:
            rows = json.loads(self._path.read_text(encoding='utf-8'))['portraits']
            places = [([float(row[key]) for key in ('cx', 'cy', 'w', 'h')], self._wall() - float(row['seen'])) for row in rows]
        except (OSError, ValueError, KeyError, TypeError):
            return []
        now = self._clock()
        kept = [_Spot(*box, now - ago, now - ago, True) for box, ago in places if ago <= KEPT_S and min(box[2:]) > 0.0]
        if kept:
            self._log(f'🖼 помню портретов: {len(kept)}')
        return kept

    def _save(self, now: float) -> None:
        """Места портретов на диск. Не записалось - не беда: после перезапуска найдутся за десять минут."""
        self._saved = now
        if self._path is None:
            return
        rows = [
            {
                'cx': round(spot.cx, 4),
                'cy': round(spot.cy, 4),
                'w': round(spot.w, 4),
                'h': round(spot.h, 4),
                'seen': round(self._wall() - (now - spot.seen)),
            }
            for spot in self._spots
            if spot.portrait
        ]
        try:
            write_atomically(self._path, json.dumps({'portraits': rows}).encode('utf-8'))
        except OSError as problem:
            self._log(f'🖼 место портрета не записано: {problem}')
