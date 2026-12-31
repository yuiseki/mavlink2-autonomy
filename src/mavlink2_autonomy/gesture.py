"""A hand held up high, or both arms out wide, means stop. There is no other sign, because a sign misread must never do more than stop."""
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


def arms_wide(joints: np.ndarray | None) -> bool:
    """Both arms stretched out to the sides, at any height from the ribs up: what people do by themselves to an aircraft."""
    if joints is None:
        return False
    x, y, sure = joints[:, 0], joints[:, 1], joints[:, 2] >= SURE
    if not (sure[list(SHOULDERS + ELBOWS + WRISTS)].all() and sure[list(HIPS)].any()):
        return False
    trunk = np.mean([y[i] for i in HIPS if sure[i]]) - np.mean(y[list(SHOULDERS)])
    if trunk <= 0:
        return False
    left = 1 if x[SHOULDERS[0]] > x[SHOULDERS[1]] else -1  # which side of the picture the left arm belongs to
    return all(way * left * (x[w] - x[s]) > 0.5 * trunk and way * left * (x[e] - x[s]) > 0 and y[s] - y[w] > -0.45 * trunk
               for way, w, e, s in zip((1, -1), WRISTS, ELBOWS, SHOULDERS))


def says_stop(joints: np.ndarray | None) -> bool:
    return hand_up(joints) or arms_wide(joints)


class Raised:
    """True once the sign has been there for `hold_s`, in at least `times` pictures. One picture without it may be missing in between, not two."""

    def __init__(self, hold_s=0.5, times=4):
        self.hold_s, self.times = hold_s, times
        self.since, self.count, self.missed = math.inf, 0, 0

    def see(self, joints, at: float) -> bool:
        if says_stop(joints):
            if not self.count:
                self.since = at
            self.count, self.missed = self.count + 1, 0
        else:
            self.missed += 1
            if self.missed > 1:
                self.count, self.since = 0, math.inf
        return self.count >= self.times and at - self.since >= self.hold_s
