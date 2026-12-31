#!/usr/bin/env python3
"""Карта шума: где, когда и насколько громко было вокруг робота (#7608).

Журнал пишет сам робот, минутами (``rob_box_mcp_tools.sounds_store``, файл ``sounds.db`` рядом с реестром карт на Sound
Pi); звука в нём нет. Скопировать файл с платы и нарисовать - где угодно, нужны numpy и Pillow::

    python noise_map.py draw sounds.db --walls wifi.jsonl --out noise.png --days 7
    python noise_map.py changes sounds.db --days 7
    python noise_map.py names sounds.db --days 7

``--walls`` - запись обхода (``wifi_survey.py record``): из неё берётся план помещения. Без неё - места без стен.

Две панели: днём (7-23 часа) и ночью, как делят санитарные нормы. Цвет - средняя громкость, ``LAeq``; стоит он только
там, где робот стоял. ``changes`` сравнивает последние дни с прошлыми такими же: где стало громче или тише. ``names``
говорит, что звучало у каждого места: вода, лай, пылесос.

Громкость в журнале - от полной шкалы микрофона. Сколько прибавить до настоящих децибел (``--zero``), скажет один
раз шумомер в телефоне рядом с роботом; по паспорту микрофона - около 123.
"""

from __future__ import annotations

import argparse
import json
import math
import sqlite3
import sys
import time
from collections import defaultdict
from contextlib import closing
from datetime import datetime
from pathlib import Path
from statistics import median
from typing import Dict, Iterable, List, NamedTuple, Optional, Sequence, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent))
import wifi_survey as survey  # noqa: E402 - рисовальщик тот же

DAY_S = 86400.0
#: Ночь по нормам - с 23 до 7 часов.
NIGHT = (23, 7)
#: Места ближе этого - одно место, м: робот встаёт туда же с точностью до ладони.
SAME_PLACE_M = 0.6
#: Паспорт MP34DT01 (микрофоны ReSpeaker): 94 дБ - это -26 дБ от полной шкалы, у синуса она на 3 дБ выше среднего.
ZERO_DBA = 123.0
#: Меньше стольких минут в часу и стольких общих часов - судить рано.
LEAST_MINUTES, LEAST_HOURS = 10, 3
#: Звук, который слышен здесь такую долю времени, подписываем у места.
OFTEN_HERE = 0.1
#: Перемена заметна уху, дБ.
NOTICEABLE_DB = 3.0
#: Звуки, которые робот знает по имени (``rob_box_voice.core.sound_tags``), - словами.
WORDS = {
    "glass": "стекло",
    "cry": "плач",
    "scream": "крик",
    "bark": "лай",
    "meow": "кошка",
    "knock": "стук",
    "doorbell": "звонок",
    "phone": "телефон",
    "alarm": "писк",
    "siren": "сирена",
    "water": "вода",
    "cough": "кашель",
    "snore": "храп",
    "vacuum": "пылесос",
    "clap": "хлопки",
    "firework": "салют",
}

#: дБА - цвет - что это. 30 и 40 - нормы для жилой комнаты ночью и днём (СанПиН 1.2.3685-21).
STEPS: Tuple[Tuple[float, Tuple[int, int, int], str], ...] = (
    (30.0, (38, 160, 90), "до 30: норма ночью"),
    (40.0, (150, 200, 60), "до 40: норма днём"),
    (50.0, (245, 180, 40), "50: негромкий разговор"),
    (60.0, (225, 90, 40), "60: разговор, телевизор"),
    (75.0, (120, 40, 60), "75: пылесос"),
)


def is_night(hour: int) -> bool:
    """Ночной ли это час."""
    return hour >= NIGHT[0] or hour < NIGHT[1]


class Minute(NamedTuple):
    """Минута на одном месте."""

    ended: float
    x: float
    y: float
    level_dba: float
    #: Что узнал по имени и какую долю минуты оно звучало.
    sounds: Dict[str, float] = {}

    @property
    def hour(self) -> int:
        return datetime.fromtimestamp(self.ended).hour

    @property
    def night(self) -> bool:
        return is_night(self.hour)


class Place(NamedTuple):
    """Место, где робот стоял: средняя громкость, сколько минут слушал и что там звучит чаще всего."""

    x: float
    y: float
    level_dba: float
    minutes: int
    who: str = ""


def read(path: Path, since: float, until: float, zero: float) -> List[Minute]:
    """Минуты за промежуток на карте, где робот был последним; уже в настоящих децибелах."""
    with closing(sqlite3.connect(f"file:{path}?mode=ro", uri=True)) as base:
        best = base.execute("SELECT map_id FROM sounds GROUP BY map_id ORDER BY MAX(t_end) DESC LIMIT 1").fetchone()
        if best is None:
            return []
        rows = base.execute(
            "SELECT t_end, robot_x, robot_y, level_dba, clips, sounds FROM sounds "
            "WHERE map_id = ? AND t_end >= ? AND t_end < ? ORDER BY t_end",
            (best[0], since, until),
        )
        return [
            Minute(ended, x, y, level + zero, {WORDS.get(name, name): n / clips for name, n in json.loads(sounds).items()})
            for ended, x, y, level, clips, sounds in rows
        ]


def loudness(levels: Sequence[float]) -> float:
    """Средняя громкость: складываются мощности, а не децибелы."""
    return 10.0 * math.log10(sum(10.0 ** (level / 10.0) for level in levels) / len(levels))


def often(levels: Sequence[float]) -> float:
    """Громкость, которая бывает часто: громче неё - четверть минут. Холодильник гудит треть часа и сюда попадает."""
    return sorted(levels)[round(0.75 * (len(levels) - 1))]


def groups(minutes: Iterable[Minute]) -> List[List[Minute]]:
    """Минуты - по местам: новая ближе :data:`SAME_PLACE_M` к месту - это оно и есть."""
    found: List[List[Minute]] = []
    for minute in minutes:
        near = [group for group in found if math.dist((group[0].x, group[0].y), (minute.x, minute.y)) < SAME_PLACE_M]
        if near:
            near[0].append(minute)
        else:
            found.append([minute])
    return found


def middle(group: Sequence[Minute]) -> Tuple[float, float]:
    """Где само место: среднее по минутам."""
    return sum(one.x for one in group) / len(group), sum(one.y for one in group) / len(group)


def sounded(minutes: Iterable[Minute]) -> List[Tuple[str, float]]:
    """Что звучало и сколько минут; дольше - первым."""
    total: Dict[str, float] = defaultdict(float)
    for minute in minutes:
        for name, share in minute.sounds.items():
            total[name] += share
    return sorted(total.items(), key=lambda item: -item[1])


def places(minutes: Iterable[Minute]) -> List[Place]:
    """Места, где робот слушал: средняя громкость и чьё место, если что-то звучит здесь хотя бы :data:`OFTEN_HERE` времени."""
    found = []
    for group in groups(minutes):
        name, spent = (sounded(group) or [("", 0.0)])[0]
        who = name if spent >= OFTEN_HERE * len(group) else ""
        found.append(Place(*middle(group), loudness([one.level_dba for one in group]), len(group), who))
    return found


def by_hours(minutes: Iterable[Minute]) -> Dict[int, List[float]]:
    """Громкость минут - по часам суток."""
    hours: Dict[int, List[float]] = defaultdict(list)
    for minute in minutes:
        hours[minute.hour].append(minute.level_dba)
    return hours


def changes(before: Sequence[Minute], after: Sequence[Minute]) -> List[Tuple[Place, float, bool]]:
    """Где стало громче или тише хотя бы на :data:`NOTICEABLE_DB`: место, на сколько, ночью ли. Сильнее - первым.

    Час сравнивается с тем же часом прошлых дней на том же месте: иначе вечер у телевизора против тихого утра сошёл бы за
    перемену. Перемена места - середина по его часам.
    """
    found = []
    since = min((one.ended for one in after), default=math.inf)
    for group in groups([*before, *after]):
        old = by_hours(one for one in group if one.ended < since)
        new = by_hours(one for one in group if one.ended >= since)
        shared = [hour for hour in new if min(len(new[hour]), len(old.get(hour, ()))) >= LEAST_MINUTES]
        for night in (False, True):
            hours = [hour for hour in shared if is_night(hour) == night]
            enough = len(hours) >= LEAST_HOURS
            by = median(often(new[hour]) - often(old[hour]) for hour in hours) if enough else 0.0
            if abs(by) >= NOTICEABLE_DB:
                level = median(often(new[hour]) for hour in hours)
                found.append((Place(*middle(group), level, sum(len(new[hour]) for hour in hours)), by, night))
    return sorted(found, key=lambda item: -abs(item[1]))


def colour(level: float) -> Tuple[int, int, int]:
    """Цвет громкости: между ступенями шкалы - плавно, за краями - крайний."""
    if level <= STEPS[0][0]:
        return STEPS[0][1]
    for (lower, dark, _), (upper, bright, _) in zip(STEPS, STEPS[1:]):
        if level <= upper:
            share = (level - lower) / (upper - lower)
            return tuple(round(a + (b - a) * share) for a, b in zip(dark, bright))
    return STEPS[-1][1]


def draw(grid: Optional[survey.Grid], minutes: Sequence[Minute], out: Path, title: str) -> None:
    """Две панели, день и ночь: план, цвет по громкости и число у каждого места."""
    import numpy as np
    from PIL import Image, ImageDraw

    left, right = min(one.x for one in minutes) - 1.5, max(one.x for one in minutes) + 1.5
    bottom, top = min(one.y for one in minutes) - 1.5, max(one.y for one in minutes) + 1.5
    if grid is not None:
        left, bottom = min(left, grid.origin[0]), min(bottom, grid.origin[1])
        right = max(right, grid.origin[0] + grid.width * grid.resolution)
        top = max(top, grid.origin[1] + grid.height * grid.resolution)
    step = max(0.02, max(right - left, top - bottom) / 420.0)
    xs, ys = np.arange(left, right, step), np.arange(top, bottom, -step)
    base, walls = survey._background(grid, xs, ys)
    zoom = max(1, round(640 / max(len(xs), len(ys))))
    margin, header, caption, legend = 28, 74, 44, 84
    wide, high = len(xs) * zoom, len(ys) * zoom
    canvas = Image.new("RGB", (max(2 * wide + 3 * margin, 1180), header + caption + high + legend + margin), (255, 255, 255))
    pen = ImageDraw.Draw(canvas)
    pen.text((margin, 20), title, fill=(25, 25, 28), font=survey._font(30))
    for number, (night, name) in enumerate(((False, "Днём, с 7 до 23"), (True, "Ночью, с 23 до 7"))):
        offset = margin + number * (wide + margin)
        stood = places([one for one in minutes if one.night == night])
        picture = base.astype(np.float32)
        if stood:
            field = survey.spread([place[:3] for place in stood], xs, ys, walls, reach_m=1.8, smooth_m=0.8)
            known = ~np.isnan(field)
            shades = np.array([colour(level) for level in field[known]], dtype=np.float32).reshape(-1, 3)
            picture[known] = 0.3 * picture[known] + 0.7 * shades
        panel = Image.fromarray(picture.clip(0, 255).astype(np.uint8)).resize((wide, high), Image.NEAREST)
        canvas.paste(panel, (offset, header + caption))
        whole = f": в среднем {loudness([one.level_dba for one in minutes if one.night == night]):.0f} дБА" if stood else ": не слушал"
        pen.text((offset, header + 6), name + whole, fill=(25, 25, 28), font=survey._font(22))
        for place in stood:
            x, y = offset + (place.x - left) / step * zoom, header + caption + (top - place.y) / step * zoom
            pen.ellipse((x - 4, y - 4, x + 4, y + 4), fill=(30, 30, 36))
            pen.text((x + 8, y - 13), f"{place.level_dba:.0f} {place.who}".rstrip(), fill=(25, 25, 28), font=survey._font(20))
    x, y = margin, header + caption + high + 24
    for _level, shade, words in STEPS:
        pen.rectangle((x, y, x + 26, y + 26), fill=shade)
        pen.text((x + 34, y), words, fill=(25, 25, 28), font=survey._font(19))
        x += 54 + int(pen.textlength(words, font=survey._font(19)))
    canvas.save(out)


def said(place: Place, by: float, night: bool) -> str:
    """Перемена словами."""
    how = "громче" if by > 0 else "тише"
    when = "ночью" if night else "днём"
    return f"({place.x:.1f}, {place.y:.1f}) {when} стало {how} на {abs(by):.0f} дБ: {place.level_dba:.0f} дБА, {place.minutes} мин"


def main(arguments: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    drawing = commands.add_parser("draw", help="нарисовать карту")
    drawing.add_argument("--walls", type=Path, help="запись обхода с планом помещения")
    drawing.add_argument("--out", type=Path, required=True)
    drawing.add_argument("--title", default="Карта шума")
    comparing = commands.add_parser("changes", help="что стало громче или тише")
    naming = commands.add_parser("names", help="что где звучало и сколько минут")
    for command in (drawing, comparing, naming):
        command.add_argument("file", type=Path)
        command.add_argument("--days", type=float, default=7.0)
        command.add_argument("--until", type=float, default=None, help="конец промежутка, unix; по умолчанию - сейчас")
        command.add_argument("--zero", type=float, default=ZERO_DBA, help="сколько прибавить до настоящих дБА")
    asked = parser.parse_args(arguments)
    until = time.time() if asked.until is None else asked.until
    minutes = read(asked.file, until - asked.days * DAY_S, until, asked.zero)
    if not minutes:
        print("за эти дни в журнале пусто", file=sys.stderr)
        return 1
    if asked.command == "names":
        for group in groups(minutes):
            heard = ", ".join(f"{name} - {spent:.0f} мин" for name, spent in sounded(group) if spent >= 0.5)
            print("({:.1f}, {:.1f}): {}".format(*middle(group), heard or "ничего по имени не узнал"))
        return 0
    if asked.command == "changes":
        before = read(asked.file, until - 2 * asked.days * DAY_S, until - asked.days * DAY_S, asked.zero)
        lines = [said(*change) for change in changes(before, minutes)]
        print("\n".join(lines) if lines else "заметных перемен нет" if before else "сравнить не с чем: прошлых дней в журнале нет")
        return 0
    grid = None
    if asked.walls is not None:
        with asked.walls.open(encoding="utf-8") as source:
            grid, _samples, _names = survey.load(source)
    draw(grid, minutes, asked.out, asked.title)
    print(f"{asked.out}: минут {len(minutes)}, мест {len(places(minutes))}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
