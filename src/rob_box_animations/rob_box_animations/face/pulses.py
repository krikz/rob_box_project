"""Short non-repeating effects on the unfolded strip. All geometry and random phases are fixed at setup."""

import numpy as np


class Pulse:
    """Normalise the event clock once. Leave the entire composed frame intact outside the pulse."""

    def __init__(self, canvas, duration, paint):
        self.canvas, self.duration, self.paint = canvas, duration, paint

    def __call__(self, t, frame):
        if not 0 <= t < self.duration:
            return frame
        return self.canvas.split(self.paint(t / self.duration, self.canvas.flat(frame)))


def pulses(canvas, centre, seed):
    x, y = canvas.X, canvas.Y
    radius = np.hypot(x - centre[0], y - centre[1])
    rng = np.random.RandomState(seed)
    sparks = rng.uniform(0.13, 0.87, len(x))
    active = rng.random_sample(len(x)) < 0.21
    height = np.concatenate([
        np.repeat((np.arange(h - 1, -1, -1) + 0.5) / h, w) for h, w in canvas.shapes.values()
    ])

    def shockwave(p, image):
        d = radius - p * (radius.max() + 4)
        ring = np.maximum(0, 1 - abs(d) / 3.2)
        return np.maximum(image, ring[:, None] * (4, 17, 25))

    def flash(p, image):
        # Crossfade to white. A white floor on top of wide eyes + teeth exceeds the 1 A lit budget.
        blend = (1 - p) ** 2
        return image * (1 - blend) + 9 * blend

    def sparkle(p, image):
        light = active * np.maximum(0, 1 - abs(p - sparks) / 0.13)
        return np.maximum(image, light[:, None] * (25, 18, 5))

    def wipe(p, image):
        d = x - (p * (canvas.width + 14) - 4)
        edge = np.maximum(0, 1 - abs(d) / 3)
        shade = 1 - np.clip((d + 11) / 11, 0, 1) * (d < 0)
        return np.maximum(image * shade[:, None], edge[:, None] * (14, 6, 25))

    def charge(p, image):
        front = p * 1.25 - height
        fill = np.clip(front * 10, 0, 1) * min(1, (1 - p) * 5)
        edge = np.maximum(0, 1 - abs(front) * 7)
        return np.maximum(image, fill[:, None] * (0, 6, 2) + edge[:, None] * (4, 14, 5))

    return {
        'shockwave': Pulse(canvas, 0.68, shockwave),
        'flash': Pulse(canvas, 0.24, flash),
        'sparkle': Pulse(canvas, 0.50, sparkle),
        'wipe': Pulse(canvas, 0.80, wipe),
        'charge': Pulse(canvas, 1.20, charge),
    }
