"""Поиск звука в квартирах, где он огибает углы по-настоящему: волна, четыре микрофона, поиск робота.

    python tools/sound_lab/wave.py --speech папка_с_записями --flats 24 --seed 6

Волна считается на плоскости: стены отражают и немного поглощают, мебель ниже звука. Нужны ``torch`` с видеокартой и ``scipy``.
"""

from __future__ import annotations

import argparse
import math

import numpy as np
import torch
from flat import BODY, Flat
from robot_modules import MICROPHONES, RATE, SOUND_M_S, Floor, direction, place
from rooms import diffuse
from sounds import KINDS, SAMPLES, Speech, robot_itself, sound_of

#: Клетка волны: микрофоны - ровно в трёх клетках от середины платы. Шаг времени - по Куранту, с.
DX = 0.032 / 3
COURANT = 0.99 / math.sqrt(2)
DT = COURANT * DX / SOUND_M_S
LONG_S = 0.35
BORDER_M = 0.2
#: На такой сетке волна верна до этих частот, Гц.
BAND_HZ = (200.0, 320.0, 4300.0, 5000.0)
#: Как у робота (``core.sound_search``).
STOPS, APART_M, NEAR_M = 8, 1.0, 1.6
#: Робот знает своё место и поворот платы с такой ошибкой, м и градусы.
PLACE_OFF_M, YAW_OFF_DEG = 0.04, 3.0
CARD = torch.device("cuda")


def click() -> np.ndarray:
    """Короткий щелчок с ровным спектром в нужных частотах."""
    when = np.arange(-140, 141) * DT
    shape = BAND_HZ[3] * np.sinc(2 * BAND_HZ[3] * when) - BAND_HZ[0] * np.sinc(2 * BAND_HZ[0] * when)
    return shape * np.hanning(len(when)) / np.abs(shape).max()


def _cells(points) -> tuple:
    """Клетки волны, в которых эти точки."""
    return tuple(torch.tensor([round((point[axis] + BORDER_M) / DX) + 1 for point in points], device=CARD) for axis in (0, 1))


def responses(flat: Flat, source, ears, soak: float) -> torch.Tensor:
    """Отклик квартиры у каждого микрофона, 16 кГц: ``[микрофон, отсчёты]``. ``soak`` - проводимость стен: 0 - не поглощают."""
    sides = [(np.arange(round((side + 2 * BORDER_M) / DX) + 2) - 1) * DX - BORDER_M for side in flat.size]
    air = np.zeros([len(side) for side in sides], bool)
    air[np.ix_(*[(side > 0) & (side < limit) for side, limit in zip(sides, flat.size)])] = True
    for box in flat.walls:
        air[np.ix_(*[(side > box[axis]) & (side < box[axis + 2]) for axis, side in enumerate(sides)])] = False
    open_ = torch.tensor(air, device=CARD, dtype=torch.float32)

    def around(field: torch.Tensor) -> torch.Tensor:
        total = torch.zeros_like(field)
        total[1:-1, 1:-1] = field[:-2, 1:-1] + field[2:, 1:-1] + field[1:-1, :-2] + field[1:-1, 2:]
        return total

    count = around(open_)
    loss = COURANT * soak * (4 - count) / 2
    now_part = open_ * (2 - COURANT**2 * count) / (1 + loss)
    near_part, old_part = open_ * COURANT**2 / (1 + loss), open_ * (loss - 1) / (1 + loss)
    now, old = torch.zeros_like(open_), torch.zeros_like(open_)
    at, listen = tuple(int(axis[0]) for axis in _cells([source])), _cells(ears)
    sent, steps = click(), int(LONG_S / DT)
    out = torch.zeros(steps, len(ears), device=CARD)
    for step in range(steps):
        new = now * now_part + old * old_part + around(now) * near_part
        if step < len(sent):
            new[at] += float(sent[step])
        old, now = now, new
        out[step] = now[listen]
    return _resampled(out, sent)


def _resampled(out: torch.Tensor, sent: np.ndarray) -> torch.Tensor:
    """Отклик без щелчка, на 16 кГц. На плоскости за фронтом волны тянется хвост: корень из частоты его убирает."""
    steps = len(out)
    tail = torch.cos(torch.linspace(0, math.pi / 2, steps // 8, device=CARD))
    out[-len(tail) :] *= tail[:, None]
    freqs = torch.fft.rfftfreq(2 * steps, DT, device=CARD)
    low, full, fade, top = BAND_HZ
    band = ((freqs - low) / (full - low)).clamp(0, 1) * (1 - ((freqs - fade) / (top - fade)).clamp(0, 1))
    spectrum = torch.fft.rfft(torch.tensor(sent, dtype=torch.float32, device=CARD), n=2 * steps)
    gain = torch.sqrt(2j * math.pi * freqs.to(torch.complex64)) * band / torch.where(band > 0, spectrum, torch.ones_like(spectrum))
    heard = torch.fft.rfft(out, n=2 * steps, dim=0) * gain[:, None]
    count = round(2 * steps * DT * RATE)
    return torch.fft.irfft(heard[: count // 2 + 1], n=count, dim=0).T


def listen(kind: str, room: torch.Tensor, chance: np.random.Generator, generator, speech: Speech) -> list:
    """Вероятности углов на каждом месте: звук ``kind``, шум самого робота на 3-20 дБ тише него и тихий фон."""
    count, size = len(room) // 4, SAMPLES + room.shape[1]
    clips = []
    for number in range(count):
        dry = torch.tensor(np.asarray(sound_of(kind, chance, speech), np.float32), device=CARD)
        wet = torch.fft.irfft(torch.fft.rfft(dry, n=size) * torch.fft.rfft(room[4 * number : 4 * number + 4], n=size), n=size)
        clips.append(wet[:, :SAMPLES].cpu().numpy())
    quiet = float(np.median([clip.std() for clip in clips])) * 10 ** (-chance.uniform(3, 20) / 20)
    itself = robot_itself(SAMPLES * (count + 3), chance, quiet)
    around = diffuse(count, SAMPLES, CARD, generator).cpu().numpy()
    around *= quiet * 10 ** (-chance.uniform(3, 12) / 20) / around.std()
    own = direction.own_noise(itself[:, -SAMPLES * 3 :].T)
    return [
        direction.heard((clip + around[number] + itself[:, SAMPLES * number : SAMPLES * (number + 1)]).T, own).angles
        for number, clip in enumerate(clips)
    ]


def hunt(flat: Flat, source, spots: list, yaws: np.ndarray, angles: list, start: int, chance: np.random.Generator) -> tuple:
    """Поиск с места ``start``, как у тула ``find_sound``: промах, сказал ли «нашёл», остановки, путь и видно ли источник сразу."""
    floor = Floor.around(flat.grid, spots[start], BODY)
    finder, now, tried, rode = place.SoundPlace(floor), start, [spots[start]], 0.0
    while len(finder.stops) < STOPS:
        here = np.array(spots[now]) + chance.normal(0, PLACE_OFF_M, 2)
        finder.add(place.Stop(*here, yaws[now] + math.radians(chance.normal(0, YAW_OFF_DEG)), angles[now]))
        found = finder.place()

        def away(number: int) -> float:
            return math.dist(spots[number], (found.x, found.y))

        if found.found and away(now) <= NEAR_M:
            break
        free = [number for number in range(len(spots)) if flat.drives(spots[now], spots[number])]
        if found.found:  # подъехать и прислушаться там
            best = min(free, key=away)
            free = [best] if away(best) <= NEAR_M else []
        else:
            fresh = {number for number in free if min(math.dist(spots[number], old) for old in tried) >= APART_M}
            free = [number for number in finder.next_stops(spots[now], spots) if number in fresh]
            tried += [spots[number] for number in free[:1]]
        if not free:
            break
        rode += math.dist(spots[now], spots[free[0]])
        now = free[0]
    seen = floor.sees(*spots[start], np.array([source[0]]), np.array([source[1]]))[0]
    return math.dist((found.x, found.y), source), found.found, len(finder.stops), rode, seen


def misses(floor: Floor, source, spots: list, yaws: np.ndarray, angles: list) -> list:
    """Там, откуда источника не видно: на сколько градусов угол мимо проёма и мимо самого источника."""
    found = []
    for spot, yaw, chance in zip(spots, yaws, angles):
        _, doors = floor.paths(*spot)
        foot = floor.foot[floor.cell(source)]
        door = doors.ravel()[foot]
        if door != foot and chance.max() > 0.1:  # слышно с одной стороны
            heard = yaw + int(chance.argmax()) * math.tau / len(chance)
            toward = [(floor.x.ravel()[door], floor.y.ravel()[door]), source]
            ways = [math.atan2(y - spot[1], x - spot[0]) for x, y in toward]
            found.append([abs(math.degrees(math.remainder(heard - way, math.tau))) for way in ways])
    return found


def _source(flat: Flat, chance: np.random.Generator) -> tuple:
    """Место звука: у стены или посреди комнаты, но не в стене."""
    while True:
        point = [chance.uniform(0.1, side - 0.1) for side in flat.size]
        if chance.random() < 0.7:
            axis = int(chance.integers(2))
            point[axis] = float(chance.choice([0.08, flat.size[axis] - 0.08]))
        if not any(box[0] - 0.03 < point[0] < box[2] + 0.03 and box[1] - 0.03 < point[1] < box[3] + 0.03 for box in flat.walls):
            return tuple(point)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--speech", required=True, help="папка с записями речи, wav 16 кГц")
    parser.add_argument("--flats", type=int, default=24)
    parser.add_argument("--starts", type=int, default=4, help="сколько раз искать каждый звук")
    parser.add_argument("--seed", type=int, default=6)
    asked = parser.parse_args()
    generator, speech = torch.Generator("cuda").manual_seed(asked.seed), Speech(asked.speech)
    # как у робота - и так, будто он о стенах не знает и всё слышит напрямик
    ways = {"знает стены": (place.OVER, []), "не знает стен": (1.0, [])}
    hidden = []
    for number in range(1, asked.flats + 1):
        chance = np.random.default_rng([asked.seed, number])
        flat = Flat(chance)
        source = _source(flat, chance)
        floor = Floor.around(flat.grid, (flat.size[0] / 2, flat.size[1] / 2), BODY)
        spots = floor.spots
        yaws = chance.integers(0, 4, len(spots)) * math.pi / 2  # на четверть круга: микрофоны остаются в своих клетках
        ears = [
            (x + math.cos(yaw) * mic_x - math.sin(yaw) * mic_y, y + math.sin(yaw) * mic_x + math.cos(yaw) * mic_y)
            for (x, y), yaw in zip(spots, yaws)
            for mic_x, mic_y in MICROPHONES
        ]
        room = responses(flat, source, ears, chance.uniform(0.04, 0.12))
        for kind in chance.choice(KINDS, 3, replace=False):
            angles = listen(str(kind), room, chance, generator, speech)
            hidden += misses(floor, source, spots, yaws, angles)
            for start in chance.choice(len(spots), asked.starts, replace=False):
                for place.OVER, rows in ways.values():
                    rows.append(hunt(flat, source, spots, yaws, angles, int(start), np.random.default_rng([asked.seed, number, start])))
        print(f"квартира {number}: мест {len(spots)}, поисков {len(rows)}", flush=True)
    door, straight = np.median(hidden, axis=0)
    print(f"источника не видно, {len(hidden)} мест: угол мимо проёма на {door:.0f}°, мимо самого источника на {straight:.0f}° (середина)")
    for way, (_, rows) in ways.items():
        table = np.array(rows, float)
        for name, some in (("все", table), ("источника сначала не видно", table[table[:, 4] == 0])):
            sure = some[some[:, 1] > 0]
            print(
                f"{way}, {name}, {len(some)}: ближе метра {np.mean(some[:, 0] < 1.0):.0%}, середина промаха {np.median(some[:, 0]):.2f} м; "
                f"сказал «нашёл» {len(sure) / len(some):.0%}, прав {np.mean(sure[:, 0] < 1.0):.0%}; "
                f"остановок {some[:, 2].mean():.1f}, путь {some[:, 3].mean():.1f} м"
            )


if __name__ == "__main__":
    main()
