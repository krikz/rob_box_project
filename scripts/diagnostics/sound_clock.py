#!/usr/bin/env python3
"""Часы робота внутри записи звука: scsynth щёлкает в известные моменты, по щелчкам запись встаёт на его время.

Зачем. Сверить голос, барабаны и лицо можно только по одним часам, а у ноутбука с микрофоном они свои. 29.12.2026 NTP
уводил часы стенда на 90 мс за четыре минуты, и сдвиг бита «85 мс» оказался ошибкой часов: на деле 23. Щелчки кладут
время робота в саму запись, точность — десятые доли миллисекунды.

Как. Пока микрофон пишет, щёлкнуть на роботе (десять тихих щелчков, музыке и голосу они не мешают)::

    ssh <Sound Pi> docker exec -i voice-assistant python3 - clicks < scripts/diagnostics/sound_clock.py > clicks.json

Потом разобрать запись на компьютере (нужен numpy). ``beat_at`` и ``bpm`` — из строки ``🎵 [music] started`` журнала
``voice-assistant``; без них — только часы::

    python3 scripts/diagnostics/sound_clock.py axis sound.wav clicks.json --beat-at 1798575187.3761 --bpm 126

Что значат числа и что уже намерено — ``docs/research/2026-12-29-when-the-robot-is-heard.md``.
"""

from __future__ import annotations

import argparse
import json
import socket
import struct
import sys
import time
import wave
from dataclasses import dataclass
from typing import Any, List, Sequence, Tuple

SCSYNTH = ("127.0.0.1", 57110)
CLICK = "rbxclick"
CLICK_HZ, CLICK_AMP, CLICK_S = 6200.0, 0.25, 0.02
#: Щелчок уходит в scsynth за столько секунд до своего момента — как ноты Renardo (``Clock.latency``).
AHEAD_S = 0.5
#: Шаг щелчков не кратен ни блоку scsynth (64 мс), ни доле обычного темпа: общего ритма с музыкой у них нет.
PAUSE_S = 0.9137
#: На столько раньше назначенного момента щелчок слышен в метре от робота (29.12.2026: 20 щелчков, разброс 0,1 мс).
HEARD_EARLY_S = 0.0227
#: Щелчок записи и щелчок списка — один и тот же, если расходятся меньше чем на столько.
SAME_S = 0.004
#: Столько щелчков нужно, чтобы не принять за них случайные стуки.
LEAST_CLICKS = 4
NTP_EPOCH_S = 2208988800
AUDIO_RATE, FREE_WHEN_DONE, MULTIPLY = 2, 2.0, 2


# ------------------------------------------------------------------ на роботе: щелчки
def _name(value: str) -> bytes:
    raw = value.encode("ascii")
    return bytes([len(raw)]) + raw


def _ugen(name: str, inputs: Sequence[Tuple[int, int]], outputs: int, special: int = 0) -> bytes:
    """UGen звуковой частоты; вход — ``(номер UGen, номер выхода)``, у константы — ``(-1, её номер)``."""
    body = _name(name) + struct.pack(">biih", AUDIO_RATE, len(inputs), outputs, special)
    body += b"".join(struct.pack(">ii", *source) for source in inputs)
    return body + bytes([AUDIO_RATE]) * outputs


def click_def(freq: float = CLICK_HZ, amp: float = CLICK_AMP, seconds: float = CLICK_S) -> bytes:
    """SynthDef щелчка: синус, сходящий на нет за ``seconds``. ``OffsetOut`` — старт внутри блока, а не на границе."""
    constants = (freq, 0.0, 1.0, seconds, FREE_WHEN_DONE, amp)
    ugens = (
        _ugen("SinOsc", ((-1, 0), (-1, 1)), 1),
        _ugen("Line", ((-1, 2), (-1, 1), (-1, 3), (-1, 4)), 1),
        _ugen("BinaryOpUGen", ((0, 0), (1, 0)), 1, MULTIPLY),
        _ugen("BinaryOpUGen", ((2, 0), (-1, 5)), 1, MULTIPLY),
        _ugen("OffsetOut", ((-1, 1), (3, 0), (3, 0)), 0),
    )
    body = _name(CLICK) + struct.pack(f">i{len(constants)}f", len(constants), *constants)
    body += struct.pack(">ii", 0, 0)  # ни параметров, ни их имён
    body += struct.pack(">i", len(ugens)) + b"".join(ugens) + struct.pack(">h", 0)
    return b"SCgf" + struct.pack(">ih", 2, 1) + body


def _padded(raw: bytes) -> bytes:
    return raw + b"\0" * (-len(raw) % 4)


def message(address: str, *values: Any) -> bytes:
    """Сообщение OSC: целые, строки и блобы."""
    tags, data = ",", b""
    for value in values:
        if isinstance(value, bytes):
            tags, data = tags + "b", data + struct.pack(">i", len(value)) + _padded(value)
        elif isinstance(value, int):
            tags, data = tags + "i", data + struct.pack(">i", value)
        else:
            tags, data = tags + "s", data + _padded(value.encode("ascii") + b"\0")
    return _padded(address.encode("ascii") + b"\0") + _padded(tags.encode("ascii") + b"\0") + data


def bundle(moment: float, body: bytes) -> bytes:
    """Связка OSC из одного сообщения со временем исполнения ``moment`` (часы машины, epoch)."""
    return b"#bundle\0" + struct.pack(">Qi", int((moment + NTP_EPOCH_S) * 2**32), len(body)) + body


def send_clicks(count: int, pause_s: float = PAUSE_S) -> List[float]:
    """Щёлкнуть ``count`` раз; возвращает назначенные моменты."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(2.0)
        sock.sendto(message("/d_recv", click_def()), SCSYNTH)
        answer = sock.recv(256)
        if not answer.startswith(b"/done"):
            raise SystemExit(f"scsynth не принял щелчок: {answer!r}")
        first = time.time() + 1.0
        moments = [first + number * pause_s for number in range(count)]
        for moment in moments:
            time.sleep(max(0.0, moment - AHEAD_S - time.time()))
            sock.sendto(bundle(moment, message("/s_new", CLICK, -1, 0, 0)), SCSYNTH)
        time.sleep(AHEAD_S + 2 * CLICK_S)
        sock.sendto(message("/d_free", CLICK), SCSYNTH)
    return moments


# ------------------------------------------------------------------ на компьютере: разбор записи
@dataclass(frozen=True)
class Axis:
    """Время робота для секунды записи: ``origin + rate * секунда``."""

    origin: float
    rate: float
    clicks: int
    worst_ms: float

    def at(self, second: Any) -> Any:
        return self.origin + self.rate * second


def read_wav(path: str) -> Tuple[Any, int]:
    """Первый канал записи (16 бит) и её частота."""
    import numpy as np

    with wave.open(path, "rb") as sound:
        if sound.getsampwidth() != 2:
            raise SystemExit("нужна запись в 16 бит")
        data = np.frombuffer(sound.readframes(sound.getnframes()), dtype="<i2")
        return data[:: sound.getnchannels()].astype(np.float32), sound.getframerate()


def band_level(samples: Any, rate: int, low: float, high: float) -> Any:
    """Огибающая полосы ``low…high`` Гц. Края полосы скруглены: у прямоугольных звон был бы слышен раньше удара."""
    import numpy as np

    spectrum = np.fft.fft(samples)
    freqs = np.fft.fftfreq(len(samples), 1.0 / rate)
    edge = 0.2 * (high - low)
    rise = np.clip((freqs - low + edge) / edge, 0.0, 1.0)
    fall = np.clip((high + edge - freqs) / edge, 0.0, 1.0)
    shape = np.sin(np.pi / 2 * rise) ** 2 * np.sin(np.pi / 2 * fall) ** 2
    return np.abs(np.fft.ifft(2.0 * spectrum * shape))


def click_starts(samples: Any, rate: int, freq: float = CLICK_HZ) -> Any:
    """Секунды записи, где в полосе щелчка начинается громкое: сами щелчки, а с ними, бывает, хэты и согласные."""
    import numpy as np

    level = band_level(samples, rate, freq - 500, freq + 500)
    floor = float(np.median(level))
    step = max(1, int(0.01 * rate))
    blocks = level[: len(level) // step * step].reshape(-1, step)
    peaks = blocks.max(axis=1)
    loud = np.flatnonzero((peaks > 12 * floor) & (np.concatenate([[0.0], peaks[:-1]]) < 0.3 * peaks))
    starts = []
    for block in loud:
        first = max(0, (block - 1) * step)
        piece = level[first: (block + 3) * step]
        starts.append((first + int(np.argmax(piece > floor + (piece.max() - floor) / 3))) / rate)
    return np.array(starts)


def axis_of(starts: Any, moments: Sequence[float]) -> Axis:
    """Прямая «секунда записи → часы робота» по щелчкам. Какой из них какой, решает рисунок промежутков: перебираются
    все пары «звук — щелчок списка», берётся сдвиг, при котором совпало больше всего."""
    import numpy as np

    heard = np.asarray(moments, dtype=float) - HEARD_EARLY_S
    base = heard[0]
    best: Tuple[int, Any, Any] = (0, None, None)
    for start in starts:
        for moment in heard - base:
            shift = moment - start
            nearest = np.abs(starts[:, None] + shift - (heard - base)[None, :])
            which = nearest.argmin(axis=0)
            same = nearest.min(axis=0) < SAME_S
            if int(same.sum()) > best[0]:
                best = (int(same.sum()), starts[which[same]], (heard - base)[same])
    count, seconds, said = best
    if count < LEAST_CLICKS:
        raise SystemExit(f"в записи нашлось щелчков: {count}, нужно хотя бы {LEAST_CLICKS}")
    rate, origin = np.polyfit(seconds, said, 1)
    left = said - (rate * seconds + origin)
    return Axis(float(base + origin), float(rate), count, float(np.abs(left).max() * 1000))


def strikes(samples: Any, rate: int, low: float, high: float) -> Any:
    """Секунды записи, где в полосе начинается удар: за 12 мс стало громче на 9 дБ. Начало — там же, где у щелчка: на
    трети подъёма."""
    import numpy as np

    level = band_level(samples, rate, low, high)
    hop = max(1, rate // 1000)
    loud = 20 * np.log10(level[: len(level) // hop * hop].reshape(-1, hop).mean(axis=1) + 1.0)
    loud = np.convolve(loud, np.ones(5) / 5, "same")
    rise = loud[12:] - loud[:-12]
    best = np.lib.stride_tricks.sliding_window_view(np.pad(rise, 60), 121).max(axis=1)
    found = []
    for at in np.flatnonzero((rise > 9.0) & (rise == best)):
        piece = level[max(0, at - 5) * hop: (at + 20) * hop]
        floor = float(np.median(piece[: 5 * hop]))
        found.append((max(0, at - 5) * hop + int(np.argmax(piece > floor + (piece.max() - floor) / 3))) / rate)
    return np.array(found)


def beat_errors(samples: Any, rate: int, axis: Axis, beat_at: float, bpm: float, low: float, high: float) -> Any:
    """На сколько миллисекунд удары полосы позже (минус — раньше) ближайшей восьмой сетки ``beat_at``, ``bpm``."""
    moments = axis.at(strikes(samples, rate, low, high))
    step = 60.0 / bpm / 2
    moments = moments[moments > beat_at - step]
    return ((moments - beat_at + step / 2) % step - step / 2) * 1000


def cluster(errors: Any, width_ms: float = 8.0) -> Tuple[int, float, float]:
    """Самая плотная кучка: сколько в ней ударов, её середина и разброс, мс."""
    import numpy as np

    errors = np.asarray(errors, dtype=float)
    near = np.abs(errors[:, None] - errors[None, :]) < width_ms
    inside = errors[near[int(near.sum(axis=1).argmax())]]
    return len(inside), float(np.median(inside)), float(inside.std())


def report(args: argparse.Namespace) -> None:
    samples, rate = read_wav(args.wav)
    with open(args.clicks, encoding="utf-8") as source:
        moments = json.load(source)["moments"]
    axis = axis_of(click_starts(samples, rate), moments)
    print(f"щелчков {axis.clicks} из {len(moments)}, остаток до {axis.worst_ms:.1f} мс; "
          f"начало записи — {axis.origin:.4f} по часам робота")
    if args.beat_at is None or args.bpm is None:
        return
    for name, low, high in (("бочка", 45, 110), ("хэт", 3000, 5500)):
        errors = beat_errors(samples, rate, axis, args.beat_at, args.bpm, low, high)
        if len(errors) >= 8:
            count, middle, spread = cluster(errors)
            print(f"{name}: {count} ударов из {len(errors)} — {middle:+.1f} ± {spread:.1f} мс от своей восьмой")


def parsed(argv: Sequence[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Часы робота внутри записи звука")
    commands = parser.add_subparsers(dest="command", required=True)
    clicks = commands.add_parser("clicks", help="щёлкнуть в scsynth и напечатать моменты (на роботе)")
    clicks.add_argument("--count", type=int, default=10)
    axis = commands.add_parser("axis", help="разобрать запись (на компьютере)")
    axis.add_argument("wav")
    axis.add_argument("clicks")
    axis.add_argument("--beat-at", type=float)
    axis.add_argument("--bpm", type=float)
    return parser.parse_args(argv)


def main(argv: Sequence[str]) -> None:
    args = parsed(argv)
    if args.command == "clicks":
        print(json.dumps({"moments": send_clicks(args.count)}))
    else:
        report(args)


if __name__ == "__main__":
    main(sys.argv[1:])
