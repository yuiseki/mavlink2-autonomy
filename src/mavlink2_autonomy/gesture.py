"""A hand held up high means stop. It is the only sign there is, because a sign misread must never do more than stop."""
from __future__ import annotations

import math

import numpy as np

HEAD, SHOULDERS, ELBOWS, WRISTS, HIPS = slice(0, 5), (5, 6), (7, 8), (9, 10), (11, 12)
SURE = 0.5


def hand_up(joints: np.ndarray | None) -> bool:
    """A wrist well above the face, and its elbow above its shoulder. Hands at the face, a phone or a hat are not enough."""
    if joints is None:
        return False
    y, sure = joints[:, 1], joints[:, 2] >= SURE
    if not (sure[HEAD].any() and sure[list(SHOULDERS)].all() and sure[list(HIPS)].any()):
        return False
    trunk = np.mean([y[i] for i in HIPS if sure[i]]) - np.mean(y[list(SHOULDERS)])
    if trunk <= 0:  # lying, or nonsense
        return False
    line = y[HEAD][sure[HEAD]].min() - 0.25 * trunk
    return any(sure[w] and sure[e] and y[w] < line and y[e] < y[s] for w, e, s in zip(WRISTS, ELBOWS, SHOULDERS))


class Raised:
    """True once a hand has been up for `hold_s`, in at least `times` pictures. One picture without it may be missing in between, not two."""

    def __init__(self, hold_s=0.5, times=4):
        self.hold_s, self.times = hold_s, times
        self.since, self.count, self.missed = math.inf, 0, 0

    def see(self, joints, at: float) -> bool:
        if hand_up(joints):
            if not self.count:
                self.since = at
            self.count, self.missed = self.count + 1, 0
        else:
            self.missed += 1
            if self.missed > 1:
                self.count, self.since = 0, math.inf
        return self.count >= self.times and at - self.since >= self.hold_s
