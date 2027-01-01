"""Весь путь в смоделированных комнатах: послушал, сам выбрал, куда отъехать, нашёл; и узнал, как повёрнута плата.

    python tools/sound_lab/tour.py --speech папка_с_записями --rooms 30 --seed 4242
"""

from __future__ import annotations

import argparse
import math

import numpy as np
import torch
from robot_modules import CELL_M, Floor, direction, place
from rooms import hear, scene_of
from sounds import KINDS, SAMPLES, Speech, robot_itself, sound_of

STOPS = 6
#: Робот знает своё место с такой ошибкой, м и градусы.
PLACE_OFF_M, YAW_OFF_DEG = 0.04, 2.0


def listen(kind: str, chance: np.random.Generator, generator, speech: Speech):
    """Комната, поворот платы и всё, что робот услышал бы на каждом из мест, где может встать."""
    scene = scene_of(kind, chance)
    board = chance.uniform(-math.pi, math.pi)
    robot = chance.uniform(-math.pi, math.pi, len(scene.stops))
    scene.yaws = robot + board
    dry = np.stack([sound_of(kind, chance, speech) for _ in scene.stops])
    heard = hear(scene, dry, torch.device("cuda"), generator, chance)
    loud = float(np.sqrt(np.square(heard[0]).mean())) * 10 ** (-chance.uniform(3, 20) / 20)
    itself = robot_itself(SAMPLES * (len(scene.stops) + 3), chance, loud)
    own = direction.own_noise(itself[:, -SAMPLES * 3 :].T)
    where = scene.stops[:, :2] + chance.normal(0, PLACE_OFF_M, (len(scene.stops), 2))
    facing = robot + chance.normal(0, math.radians(YAW_OFF_DEG), len(robot))
    stops = []
    for number in range(len(scene.stops)):
        clip = (heard[number] + itself[:, SAMPLES * number : SAMPLES * (number + 1)]).T
        stops.append(place.Stop(where[number][0], where[number][1], facing[number], direction.heard(clip, own).angles))
    return scene, board, stops


def search(scene, board: float, stops: list) -> list:
    """Промах, кружок и «нашёл» после каждой остановки."""
    finder = place.SoundPlace(Floor((0.0, 0.0), np.ones([math.ceil(side / CELL_M) for side in scene.size[:2]], bool)))
    at, left, out = 0, set(range(len(stops))), []
    while left and len(out) < STOPS:
        left.discard(at)
        here = stops[at]
        finder.add(place.Stop(here.x, here.y, here.yaw + board, here.angles))
        found = finder.place()
        out.append((math.dist((found.x, found.y), scene.source[:2]), found.radius_m, found.found))
        near = [n for n in left if 0.6 < math.dist((stops[n].x, stops[n].y), (here.x, here.y)) < 2.6] or list(left)
        if near:
            at = near[finder.next_stops((here.x, here.y), [(stops[n].x, stops[n].y) for n in near])[0]]
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--speech", required=True, help="папка с записями речи, wav 16 кГц")
    parser.add_argument("--rooms", type=int, default=30, help="комнат на каждый род звука")
    parser.add_argument("--seed", type=int, default=4242)
    asked = parser.parse_args()
    chance = np.random.default_rng(asked.seed)
    generator = torch.Generator("cuda").manual_seed(asked.seed)
    speech = Speech(asked.speech)
    table, turned = {}, {}
    for kind in KINDS:
        for _ in range(asked.rooms):
            scene, board, stops = listen(kind, chance, generator, speech)
            for count, row in enumerate(search(scene, board, stops), 1):
                table.setdefault((kind, count), []).append(row)
            if len(stops) >= 8:
                turn, times = place.board_yaw(stops[:8], (0.0, 0.0), tuple(scene.size[:2]))
                turned.setdefault(kind, []).append((abs(math.degrees(math.remainder(turn - board, math.tau))), times))
    print("середина промаха и доля ближе полуметра")
    for count in range(2, STOPS + 1):
        whole = np.array([row for kind in KINDS for row in table.get((kind, count), [])], float)
        line = "  ".join(
            f"{kind} {np.median(some[:, 0]):.2f} м {np.mean(some[:, 0] < 0.5):.0%}"
            for kind in KINDS
            for some in [np.array(table[kind, count], float)]
        )
        sure = whole[whole[:, 2] > 0]
        right = f"{np.mean(sure[:, 0] < 0.6):.0%}" if len(sure) else "-"
        print(f"остановок {count}: {line} | все {np.mean(whole[:, 0] < 0.5):.0%}, сказал «нашёл» {len(sure) / len(whole):.0%}, прав {right}")
    print("как повёрнута плата, по восьми остановкам")
    for kind, rows in turned.items():
        some = np.array(rows)
        sure = some[some[:, 1] > 100]
        print(f"  {kind}: {np.median(some[:, 0]):.1f}°, уверен {len(sure)} из {len(some)}, из них в 10° - {int((sure[:, 0] < 10).sum())}")


if __name__ == "__main__":
    main()
