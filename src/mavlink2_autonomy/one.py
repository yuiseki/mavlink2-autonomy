"""Keeps to one person in the picture."""
from __future__ import annotations

import math

import numpy as np

from .detect import Thing


def overlap(a, b) -> float:
    """0 to 1: the shared part of two boxes."""
    w, h = min(a[2], b[2]) - max(a[0], b[0]), min(a[3], b[3]) - max(a[1], b[1])
    if w <= 0 or h <= 0:
        return 0.0
    return w * h / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - w * h)


class One:
    """Nothing jumps: it knows where that one was and how fast it went, and looks there.

    It takes the one nearest to the middle, after `sure` pictures in a row, and never changes over to another by itself:
    gone for longer than `lost_s` is gone. `find` says where it is, as (x, y, size) from the middle of the picture in parts
    of its width, size being the height; None for the size when the edge of the picture cuts it off, because its height
    does not tell the distance then. While two could be the one, `find` says nothing, and the aircraft stops.

    Seen from high above, a model takes the shadow of a person for the person. Fly low, with the camera near level.
    """

    def __init__(self, detector, kind="person", lost_s=1.5, sure=5, start=0.5, least=0.15):
        self.detector, self.kind, self.lost_s, self.sure = detector, kind, lost_s, sure
        self.start, self.least = start, least  # it takes less to go on with one than to begin with it
        self.box, self.speed, self.at, self.times = None, np.zeros(4), -math.inf, 0
        self.seen: list[Thing] = []
        self.thing: Thing | None = None  # the one, in the last picture that was looked at
        self.gone, self.why = False, "nothing yet"
        self.doubt = False  # in the last picture two could be the one

    def find(self, img, now: float):
        h, w = img.shape[:2]
        self.thing, self.doubt = None, False
        self.seen = [t for t in self.detector.find(img) if t.kind == self.kind and t.score >= self.least]
        boxes = [(np.array(t.box) / w, t) for t in self.seen]
        if self.gone or self.times >= self.sure and now - self.at > self.lost_s:
            self.gone, self.why = True, "gone"
            return None
        if self.box is None:
            able = [(abs((b[0] + b[2]) / 2 - 0.5), n) for n, (b, t) in enumerate(boxes) if t.score >= self.start]
            if not able:
                return None
            self.box, self.thing = boxes[min(able)[1]]
            self.speed, self.at, self.times = np.zeros(4), now, 1
            return self._answer(h / w, self.box) if self.sure <= 1 else None
        # Where it should be now. Not far: a guess gets worse with every picture that misses it.
        guess = self.box + self.speed * min(now - self.at, 0.3)
        near = sorted(((overlap(guess, b), n) for n, (b, _) in enumerate(boxes)), reverse=True)
        near = [(o, *boxes[n]) for o, n in near if o > 0.25]
        if not near:
            self.why = "not in the picture"
            if self.times < self.sure:
                self.box, self.times = None, 0
            return None
        # Two people, not two boxes of one.
        if len(near) > 1 and near[1][0] > 0.7 * near[0][0] and overlap(near[0][1], near[1][1]) < 0.6:
            self.doubt, self.why = True, "two of them"
            return None
        _, new, self.thing = near[0]
        dt, before = max(now - self.at, 1e-3), self.box
        self.box = guess + 0.6 * (new - guess)
        if self.times > 1:
            self.speed = 0.7 * self.speed + 0.3 * (self.box - before) / dt if dt < 0.5 else np.zeros(4)
        self.at, self.times, self.why = now, self.times + 1, ""
        return self._answer(h / w, new) if self.times >= self.sure else None

    def _answer(self, high, new):
        """`new` is the box as the model saw it: the smoothed one comes to the edge later."""
        x0, y0, x1, y1 = map(float, self.box)
        cut = min(y0, new[1]) < 0.012 or max(y1, new[3]) > high - 0.012
        return (x0 + x1) / 2 - 0.5, (y0 + y1 - high) / 2, None if cut else y1 - y0
