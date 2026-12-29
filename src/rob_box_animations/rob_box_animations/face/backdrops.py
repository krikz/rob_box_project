"""Additional backgrounds for the five rover panels. All positions are in LEDs, time in seconds."""

import math

import numpy as np


def _cheeks(height, width):
    """Round cheeks at both ends of the mouth panel, nothing behind the lips."""
    row, column = np.mgrid[0:height, 0:width]
    middle = (width - 1) / 2
    far = np.hypot((np.abs(column - middle) - middle + 1.5) / 4.0, (row - (height - 1) / 2) / 4.0)
    return np.clip(1.6 * (1.0 - far), 0.0, 1.0).ravel()


class Backdrops:
    """Static geometry and particle seeds shared across frames. No random draws in the render loop."""

    def __init__(self, canvas, level, seed):
        self.canvas, self.level = canvas, level
        self.x, self.y = canvas.X, canvas.Y
        rng = np.random.RandomState(seed)
        col = self.x.astype(int)
        self.flakes = rng.uniform(0, 15, canvas.width)[col]
        self.speed = rng.uniform(1.3, 2.8, canvas.width)[col]
        self.phase = rng.uniform(0, math.tau, len(col))
        self.stars_on = rng.random_sample(len(col)) < 0.18
        # The mouth has five rows. Bars start at the foot of each panel, even on the suspended display.
        self.row = np.concatenate([
            np.repeat(np.arange(h - 1, -1, -1), w) for h, w in canvas.shapes.values()
        ])
        self.height = np.concatenate([np.full(h * w, h) for h, w in canvas.shapes.values()])
        self.bar = np.floor(self.x / 2)
        self.gradient = np.array([(0.0, 1, 0.6), (0.25, 1, 0.1), (1, 0.65, 0), (1, 0.08, 0.25)])[
            self.row * 4 // self.height
        ]
        self.blush = np.concatenate([_cheeks(h, w) if name == 'mouth' else np.ones(h * w)
                                     for name, (h, w) in canvas.shapes.items()])

    def _light(self, strength, color):
        return self.canvas.split(strength[:, None] * self.level * color)

    def snow(self, t):
        distance = (self.flakes + t * self.speed) % 15 - 2 - self.y
        return self._light(np.maximum(0, 1 - abs(distance) / 1.15), (0.77, 0.90, 1))

    def stars(self, t):
        twinkle = (0.5 + 0.5 * np.cos(self.phase + t * (1.8 + self.phase / 3))) ** 2
        return self._light(self.stars_on * twinkle, (0.72, 0.82, 1))

    def aurora(self, t):
        ridge = 3.5 + 1.6 * np.sin(self.x * 0.24 - t * 0.9) + 0.9 * np.sin(self.x * 0.53 + t * 0.6)
        d = self.y - ridge
        veil = np.exp(-0.25 * (d + 1.7) ** 2) * (0.6 + 0.4 * np.sin(self.x * 0.86 + t))
        rim = np.exp(-0.6 * d ** 2)
        rgb = np.maximum(veil[:, None] * (0.65, 0.08, 1), rim[:, None] * (0.02, 1, 0.54))
        return self.canvas.split(rgb * self.level)

    def scanline(self, t):
        d = (t * 6 - self.y + 1) % (self.canvas.height + 3) - 1
        return self._light(np.maximum(0, np.minimum(1 + d, 1 - d / 2.8)), (0.0, 0.82, 1))

    def heartbeat(self, t, beats=None):
        """One double beat per cycle, free running at 72 BPM without a track. On the mouth it is a blush of the cheeks:
        a whole panel of red behind the smile was a red box, not a face (camera, 29.12.2026)."""
        p = (t * 1.2 if beats is None else beats) % 1
        tap = math.exp(-((p - 0.1) / 0.085) ** 2) + 0.58 * math.exp(-((p - 0.34) / 0.11) ** 2)
        return self._light((0.12 + 0.86 * tap) * self.blush, (1, 0.04, 0.21))

    def equalizer(self, t, beats=None, level=None, bands=None):
        """Animated bars: the measured ``bands`` of the music (bass on the left of the unfolded strip), else the speech
        amplitude, else the DJ beat or a demo clock."""
        p = math.tau * (t * 1.6 if beats is None else beats)
        amplitude = 0.7 + 0.3 * math.cos(p) if level is None else np.clip(level, 0, 1)
        if bands is not None and level is None:
            amplitude = np.interp(self.bar, np.linspace(0, self.bar.max(), len(bands)), bands)
        bars = 0.62 + 0.24 * np.cos(self.bar * 1.3 - p) + 0.14 * np.sin(self.bar * 2.7 + 2 * p)
        return self._light(np.clip(self.height * amplitude * bars - self.row, 0, 1), self.gradient)
