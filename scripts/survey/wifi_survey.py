#!/usr/bin/env python3
"""Карта Wi-Fi: что робот слышал и где он в это время был.

Записать - на плате робота (хост, нужен sudo ради ``wpa_cli``), рядом положить ``pose_stream.py``::

    python3 wifi_survey.py record --out wifi.jsonl --minutes 60

Робот едет сам, за человеком или с пульта - записи всё равно: она только слушает эфир и смотрит, где робот. Стоит он -
слушает раз в пять минут. Связь плата не теряет: опрашиваются только каналы, где кто-то уже слышен (0,4 с), весь эфир -
раз в две минуты (4 с), а основная сеть робота идёт по проводу.

Нарисовать - где угодно, нужны numpy и Pillow::

    python wifi_survey.py draw wifi.jsonl --out wifi.png --network "Имя сети" --network "Другая"

Цвет стоит только там, где робот был: дальше метра от его следа и за стеной карта молчит, а не гадает. Имена сетей и
адреса точек - чужие данные: файл записи в репозиторий не кладём.
"""

from __future__ import annotations

import argparse
import base64
import json
import math
import signal
import subprocess
import sys
import threading
import time
import zlib
from pathlib import Path
from typing import Dict, Iterable, List, NamedTuple, Optional, Sequence, Tuple

#: Поля ответа ``wpa_cli bss``: адрес точки, частота, уровень, возраст, имя сети.
BSS_MASK = 0x2 | 0x4 | 0x80 | 0x200 | 0x1000
#: Слушать заново, если робот сдвинулся или повернулся на столько: в корпусе антенну с одной стороны закрывает железо.
MOVE_M, TURN_RAD = 0.25, math.radians(45)
STILL_EVERY_S, FULL_EVERY_S = 300.0, 120.0
#: Не чаще: возраст точки ``wpa_cli`` отдаёт целыми секундами, иначе прошлый ответ не отличить от нового.
MIN_GAP_S = 1.6
QUICK_WAIT_S, FULL_WAIT_S = 1.5, 8.0
#: Место старше этого не годится: робот мог уехать.
POSE_FRESH_S = 2.5
#: Контейнер с ROS перезапустили - пробовать подключиться к нему снова раз в столько.
REOPEN_S = 10.0
#: Точку в этой записи знаем, а сейчас не услышали: считаем, что тут она на краю слышимости, дБм.
SILENT_DBM = -92.0
#: Нигде не тише этого - значит, точка едет вместе с роботом: это его собственный роутер.
ON_BOARD_DBM = -45.0

ROS_SHELL = (
    "source /opt/ros/lyrical/setup.bash >/dev/null 2>&1; "
    "source /ws/install/setup.bash >/dev/null 2>&1; "
    "export RUST_LOG=error; exec python3 -u /tmp/survey_pose_stream.py"
)


class Heard(NamedTuple):
    """Одна точка доступа в одном опросе."""

    bssid: str
    freq: int
    level: int
    age: int
    ssid: str


class Sample(NamedTuple):
    """Где робот был и что слышал: адрес точки - уровень, дБм."""

    x: float
    y: float
    yaw: float
    levels: Dict[str, int]


# --------------------------------------------------------------------------- запись


def parse_bss(text: str) -> List[Heard]:
    """Разобрать ответ ``wpa_cli bss RANGE=0- MASK=…``: строки ``ключ=значение``, новая точка - с ``bssid``."""
    found: List[Dict[str, str]] = []
    for line in text.splitlines():
        key, separator, value = line.partition("=")
        if not separator:
            continue
        if key == "bssid":
            found.append({})
        if found:
            found[-1][key] = value
    heard = []
    for item in found:
        try:
            heard.append(
                Heard(item["bssid"], int(item["freq"]), int(item["level"]), int(item["age"]), item.get("ssid", ""))
            )
        except (KeyError, ValueError):
            continue
    return heard


def turned(first: float, second: float) -> float:
    """Угол между курсами, радианы, от 0 до pi."""
    return abs(math.remainder(first - second, math.tau))


def should_listen(
    pose: Sequence[float],
    last_pose: Optional[Sequence[float]],
    since_last_s: float,
    still_every_s: float = STILL_EVERY_S,
) -> bool:
    """Пора ли слушать: ещё ни разу, робот сдвинулся, повернулся или давно стоит."""
    if last_pose is None:
        return True
    if since_last_s < MIN_GAP_S:
        return False
    moved = math.hypot(pose[0] - last_pose[0], pose[1] - last_pose[1])
    return moved >= MOVE_M or turned(pose[2], last_pose[2]) >= TURN_RAD or since_last_s >= still_every_s


class Radio:
    """Опрос эфира через ``wpa_cli`` той же платы."""

    def __init__(self, interface: str) -> None:
        self._command = ["sudo", "-n", "wpa_cli", "-i", interface]
        self._channels: List[int] = []
        self._full_at = -math.inf

    def _ask(self, *words: str) -> str:
        done = subprocess.run([*self._command, *words], capture_output=True, text=True, timeout=10)
        return done.stdout

    def listen(self) -> List[Heard]:
        """Один опрос. Пусто - эфир занят или никого: такой опрос не записывают."""
        now = time.monotonic()
        full = not self._channels or now - self._full_at >= FULL_EVERY_S
        request = ["scan"] if full else ["scan", "freq=" + ",".join(map(str, self._channels))]
        if "OK" not in self._ask(*request):
            return []
        deadline = now + (FULL_WAIT_S if full else QUICK_WAIT_S)
        fresh: List[Heard] = []
        while time.monotonic() < deadline:
            time.sleep(0.1)
            fresh = [item for item in parse_bss(self._ask("bss", "RANGE=0-", f"MASK={BSS_MASK:#x}")) if item.age == 0]
            if fresh:
                break
        if full and fresh:
            self._full_at = time.monotonic()
            self._channels = sorted({*self._channels, *(item.freq for item in fresh)})
        return fresh


class PoseFeed:
    """Строки ``pose_stream.py`` из контейнера: последнее место и карты - по мере прихода."""

    def __init__(self, container: str) -> None:
        source = Path(__file__).with_name("pose_stream.py").read_bytes()
        subprocess.run(
            ["docker", "exec", "-i", container, "bash", "-c", "cat > /tmp/survey_pose_stream.py"],
            input=source,
            check=True,
            timeout=30,
        )
        self._process = subprocess.Popen(
            ["docker", "exec", "-i", container, "bash", "-c", ROS_SHELL],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
        )
        self._lock = threading.Lock()
        self._pose: Optional[Tuple[float, List[float]]] = None
        self._maps: List[dict] = []
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self) -> None:
        for line in self._process.stdout:
            try:
                message = json.loads(line)
            except ValueError:
                continue
            with self._lock:
                if "pose" in message:
                    self._pose = (time.monotonic(), message["pose"])
                elif "map" in message:
                    self._maps.append(message)

    @property
    def alive(self) -> bool:
        return self._process.poll() is None

    def pose(self) -> Optional[List[float]]:
        """Последнее место или ``None``, если оно устарело."""
        with self._lock:
            if self._pose is None or time.monotonic() - self._pose[0] > POSE_FRESH_S:
                return None
            return self._pose[1]

    def take_maps(self) -> List[dict]:
        """Новые карты с прошлого раза."""
        with self._lock:
            maps, self._maps = self._maps, []
        return maps

    def close(self) -> None:
        if self._process.stdin:
            self._process.stdin.close()
        try:
            self._process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self._process.kill()


def open_feed(container: str) -> Optional[PoseFeed]:
    """Подключиться к контейнеру; его сейчас нет или он перезапускается - ``None``."""
    try:
        return PoseFeed(container)
    except (subprocess.SubprocessError, OSError):
        return None


def record(out: Path, interface: str, container: str, minutes: float, still_every_s: float = STILL_EVERY_S) -> int:
    """Писать, пока не выйдет время или не остановят (SIGINT, SIGTERM). Сколько опросов записано."""
    stop = threading.Event()
    for name in (signal.SIGINT, signal.SIGTERM):
        signal.signal(name, lambda *_: stop.set())
    radio, feed = Radio(interface), open_feed(container)
    finish = time.monotonic() + minutes * 60.0
    reopen_at = time.monotonic() + REOPEN_S
    last_pose: Optional[List[float]] = None
    last_at = -math.inf
    written = 0
    with out.open("a", encoding="utf-8") as sink:

        def put(payload: dict) -> None:
            sink.write(json.dumps(payload, ensure_ascii=False, separators=(",", ":")) + "\n")
            sink.flush()

        while not stop.wait(0.2) and time.monotonic() < finish:
            now = time.monotonic()
            if feed is None or not feed.alive:
                if now >= reopen_at:
                    feed, reopen_at = open_feed(container), now + REOPEN_S
                continue
            for message in feed.take_maps():
                put(message)
            pose = feed.pose()
            if pose is None or not should_listen(pose, last_pose, now - last_at, still_every_s):
                continue
            heard = radio.listen()
            after = feed.pose() or pose
            last_pose, last_at = pose, now
            if not heard:
                continue
            middle = [(pose[0] + after[0]) / 2, (pose[1] + after[1]) / 2, after[2]]
            put(
                {
                    "t": time.time(),
                    "pose": [round(value, 3) for value in middle],
                    "heard": [[item.bssid, item.freq, item.level, item.ssid] for item in heard],
                }
            )
            written += 1
    if feed is not None:
        feed.close()
    return written


# --------------------------------------------------------------------------- рисунок


class Grid(NamedTuple):
    """Карта помещения: клетки как у ``nav_msgs/OccupancyGrid`` (-1 неизвестно, 0 свободно, 100 занято)."""

    width: int
    height: int
    resolution: float
    origin: Tuple[float, float]
    cells: bytes


def load(lines: Iterable[str]) -> Tuple[Optional[Grid], List[Sample], Dict[str, str]]:
    """Файл записи: последняя карта, опросы и имя сети каждой точки."""
    grid: Optional[Grid] = None
    samples: List[Sample] = []
    names: Dict[str, str] = {}
    for line in lines:
        if not line.strip():
            continue
        message = json.loads(line)
        if "map" in message:
            info = message["map"]
            cells = zlib.decompress(base64.b64decode(info["cells"]))
            grid = Grid(info["width"], info["height"], info["resolution"], tuple(info["origin"][:2]), cells)
        elif "heard" in message:
            levels = {bssid: level for bssid, _freq, level, _ssid in message["heard"]}
            names.update({bssid: ssid for bssid, _freq, _level, ssid in message["heard"] if ssid})
            samples.append(Sample(*message["pose"], levels))
    return grid, samples, names


def network_levels(samples: Sequence[Sample], names: Dict[str, str], network: str) -> List[Tuple[float, float, float]]:
    """Точки ``(x, y, дБм)`` одной сети: у сети бывает несколько передатчиков, берём самый громкий.

    Сеть в записи есть, а в этом опросе её нет - :data:`SILENT_DBM`: молчание тоже ответ."""
    members = {bssid for bssid, ssid in names.items() if ssid == network}
    if not members:
        return []
    points = []
    for sample in samples:
        heard = [level for bssid, level in sample.levels.items() if bssid in members]
        points.append((sample.x, sample.y, float(max(heard)) if heard else SILENT_DBM))
    return points


def loudest_networks(samples: Sequence[Sample], names: Dict[str, str], count: int) -> List[str]:
    """Сети, которые слышно чаще всего; при равенстве - какая громче. Роутер самого робота не в счёт."""
    ranked = []
    for network in sorted(set(names.values())):
        levels = [level for _x, _y, level in network_levels(samples, names, network)]
        heard = [level for level in levels if level > SILENT_DBM]
        if min(levels) < ON_BOARD_DBM:
            ranked.append((-len(heard), -sum(heard) / max(1, len(heard)), network))
    return [network for _often, _loud, network in sorted(ranked)[:count]]


def reachable(points, xs, ys, walls, reach_m: float):
    """Клетки не дальше ``reach_m`` от опросов по полу: сквозь стену цвет не идёт, за ней робот не слушал."""
    import numpy as np

    step = abs(float(xs[1] - xs[0]))
    seen = np.zeros((len(ys), len(xs)), dtype=bool)
    for x, y, _level in points:
        column, row = round((x - float(xs[0])) / step), round((float(ys[0]) - y) / step)
        if 0 <= row < len(ys) and 0 <= column < len(xs):
            seen[row, column] = True
    for turn in range(round(reach_m / step)):
        grown = seen.copy()
        grown[1:] |= seen[:-1]
        grown[:-1] |= seen[1:]
        grown[:, 1:] |= seen[:, :-1]
        grown[:, :-1] |= seen[:, 1:]
        if turn % 2:  # через раз и по диагонали: иначе вместо круга выходит ромб
            grown[1:, 1:] |= seen[:-1, :-1]
            grown[:-1, :-1] |= seen[1:, 1:]
            grown[1:, :-1] |= seen[:-1, 1:]
            grown[:-1, 1:] |= seen[1:, :-1]
        seen = grown & ~walls
    return seen


def spread(points, xs, ys, walls, reach_m: float = 0.9, smooth_m: float = 0.45):
    """Уровень в каждой клетке по соседним опросам: взвешенное среднее; ``nan`` там, куда :func:`reachable` не дошла."""
    import numpy as np

    grid_x, grid_y = np.meshgrid(xs, ys)
    weights = np.zeros_like(grid_x)
    total = np.zeros_like(grid_x)
    for x, y, level in points:
        weight = np.exp(-((grid_x - x) ** 2 + (grid_y - y) ** 2) / (2.0 * smooth_m**2))
        weights += weight
        total += weight * level
    with np.errstate(invalid="ignore", divide="ignore"):
        field = total / weights
    field[~reachable(points, xs, ys, walls, reach_m)] = np.nan
    return field


#: Уровень, дБм - цвет - что он значит для человека. Границы обычные для Wi-Fi: видео и звонки держатся до -67.
SCALE_STEPS: Tuple[Tuple[float, Tuple[int, int, int], str], ...] = (
    (-50.0, (38, 160, 90), "отлично"),
    (-62.0, (150, 200, 60), "хорошо: видео и звонки"),
    (-72.0, (245, 180, 40), "слабо: письма и чат"),
    (-81.0, (225, 90, 40), "еле-еле"),
    (-90.0, (120, 40, 60), "не ловит"),
)
VIDEO_DBM = -67.0


def colour(level: float) -> Tuple[int, int, int]:
    """Цвет уровня: между ступенями шкалы - плавно, за краями - крайний."""
    if level >= SCALE_STEPS[0][0]:
        return SCALE_STEPS[0][1]
    for (upper, bright, _), (lower, dark, _) in zip(SCALE_STEPS, SCALE_STEPS[1:]):
        if level >= lower:
            share = (upper - level) / (upper - lower)
            return tuple(round(a + (b - a) * share) for a, b in zip(bright, dark))
    return SCALE_STEPS[-1][1]


def good_share(points: Sequence[Tuple[float, float, float]]) -> float:
    """На какой доле опросов сети хватает на видео и звонки, от 0 до 1."""
    return sum(level >= VIDEO_DBM for _x, _y, level in points) / len(points)


def draw(grid: Optional[Grid], samples: Sequence[Sample], names: Dict[str, str], networks: Sequence[str], out: Path,
         title: str = "") -> None:
    """Картинка: карта, поверх - цвет одной сети, серая линия - где робот проехал. По панели на сеть."""
    import numpy as np
    from PIL import Image, ImageDraw

    left = min(sample.x for sample in samples) - 1.2
    right = max(sample.x for sample in samples) + 1.2
    bottom = min(sample.y for sample in samples) - 1.2
    top = max(sample.y for sample in samples) + 1.2
    if grid is not None:
        left, bottom = min(left, grid.origin[0]), min(bottom, grid.origin[1])
        right = max(right, grid.origin[0] + grid.width * grid.resolution)
        top = max(top, grid.origin[1] + grid.height * grid.resolution)
    step = max(0.02, max(right - left, top - bottom) / 420.0)
    xs, ys = np.arange(left, right, step), np.arange(top, bottom, -step)
    base, walls = _background(grid, xs, ys)
    panels = []
    for network in networks:
        points = network_levels(samples, names, network)
        field = spread(points, xs, ys, walls)
        picture = base.astype(np.float32)
        known = ~np.isnan(field)
        shades = np.array([colour(level) for level in field[known]], dtype=np.float32).reshape(-1, 3)
        picture[known] = 0.3 * picture[known] + 0.7 * shades
        panels.append((network, points, Image.fromarray(picture.clip(0, 255).astype(np.uint8))))
    _compose(panels, samples, (left, top, step), out, title, ImageDraw, Image)


def _background(grid: Optional[Grid], xs, ys):
    """Карта в тех же клетках, что и поле: свободное светлое, стены тёмные, неизвестное серое; и где стены."""
    import numpy as np

    base = np.full((len(ys), len(xs), 3), 214, dtype=np.uint8)
    if grid is None:
        return base, np.zeros((len(ys), len(xs)), dtype=bool)
    cells = np.frombuffer(grid.cells, dtype=np.int8).reshape(grid.height, grid.width)
    columns = np.floor((xs - grid.origin[0]) / grid.resolution).astype(int)
    rows = np.floor((ys - grid.origin[1]) / grid.resolution).astype(int)
    inside_x = (columns >= 0) & (columns < grid.width)
    inside_y = (rows >= 0) & (rows < grid.height)
    values = np.full((len(ys), len(xs)), -1, dtype=int)
    values[np.ix_(inside_y, inside_x)] = cells[np.ix_(rows[inside_y], columns[inside_x])]
    base[values == 0] = (248, 248, 246)
    base[values >= 50] = (40, 40, 44)
    return base, values >= 50


def _font(size: int):
    from PIL import ImageFont

    for name in ("segoeui.ttf", "DejaVuSans.ttf", "arial.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default()


def _compose(panels, samples, frame, out: Path, title: str, drawing, imaging) -> None:
    """Панели в ряд, под ними шкала словами."""
    left, top, step = frame
    zoom = max(1, round(640 / max(max(panel.size) for _, _, panel in panels)))
    margin, header, caption, legend = 28, 74 if title else 24, 44, 78
    width = sum(panel.width * zoom + margin for _, _, panel in panels) + margin
    height = header + caption + max(panel.height for _, _, panel in panels) * zoom + legend + margin
    canvas = imaging.new("RGB", (max(width, 900), height), (255, 255, 255))
    pen = drawing.Draw(canvas)
    if title:
        pen.text((margin, 22), title, fill=(25, 25, 28), font=_font(30))
    offset = margin
    for network, points, panel in panels:
        big = panel.resize((panel.width * zoom, panel.height * zoom), imaging.NEAREST)
        canvas.paste(big, (offset, header + caption))
        words = f"{network}: на видео хватает на {good_share(points):.0%} пути".replace("%", " %")
        pen.text((offset, header + 6), words, fill=(25, 25, 28), font=_font(22))
        track = [
            (offset + (sample.x - left) / step * zoom, header + caption + (top - sample.y) / step * zoom)
            for sample in samples
        ]
        if len(track) > 1:
            pen.line(track, fill=(70, 70, 78), width=2)
        for x, y in track:
            pen.ellipse((x - 3, y - 3, x + 3, y + 3), fill=(30, 30, 36))
        offset += big.width + margin
    x, y = margin, height - legend + 8
    for _limit, shade, words in SCALE_STEPS:
        pen.rectangle((x, y, x + 26, y + 26), fill=shade)
        pen.text((x + 34, y), words, fill=(25, 25, 28), font=_font(19))
        x += 54 + int(pen.textlength(words, font=_font(19)))
    canvas.save(out)


def main(arguments: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    recording = commands.add_parser("record", help="слушать на роботе")
    recording.add_argument("--out", type=Path, required=True)
    recording.add_argument("--interface", default="wlan0")
    recording.add_argument("--container", default="voice-assistant", help="контейнер с ROS 2 на этой же плате")
    recording.add_argument("--minutes", type=float, default=60.0)
    recording.add_argument("--still", type=float, default=STILL_EVERY_S, help="как часто слушать стоя, секунд")
    drawing = commands.add_parser("draw", help="нарисовать карту")
    drawing.add_argument("file", type=Path)
    drawing.add_argument("--out", type=Path, required=True)
    drawing.add_argument("--network", action="append", default=[], help="имя сети; не названа - две самые слышные")
    drawing.add_argument("--title", default="")
    options = parser.parse_args(arguments)
    if options.command == "record":
        written = record(options.out, options.interface, options.container, options.minutes, options.still)
        print(f"опросов записано: {written}")
        return 0
    with options.file.open(encoding="utf-8") as source:
        grid, samples, names = load(source)
    if not samples:
        print("в записи нет ни одного опроса", file=sys.stderr)
        return 1
    networks = options.network or loudest_networks(samples, names, 2)
    if not networks:
        print("слышно только роутер самого робота: проедьте дальше", file=sys.stderr)
        return 1
    unknown = [network for network in networks if network not in names.values()]
    if unknown:
        print(f"таких сетей в записи нет: {', '.join(unknown)}", file=sys.stderr)
        return 1
    draw(grid, samples, names, networks, options.out, options.title)
    print(f"{options.out}: опросов {len(samples)}, сетей {len(networks)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
