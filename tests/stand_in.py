"""Stand-ins for the camera, the model and a person, for all tests that fly."""
import random
import socket
import threading
import time

import numpy as np

from mavlink2_autonomy.detect import Thing
from test_gesture import UP

__all__ = "UP", "Eyes", "free_port", "later"


class Eyes:
    """Stands in for Live and for the model at once: a person at `x` of the width, or nobody."""

    def __init__(self, x=0.5, joints=None):
        self.x, self.joints, self.n, self.blind, self.broken = x, joints, 0, False, False

    def next(self, after, timeout_s=0.5):
        time.sleep(0.05)
        if self.blind:
            return None
        self.n += 1
        return self.n, np.zeros((540, 960, 3), np.uint8), time.monotonic()

    def find(self, img):
        if self.broken:
            raise RuntimeError("model")
        return [] if self.x is None else [Thing("person", 0.9, (self.x * 960 - 30, 170, self.x * 960 + 30, 370), self.joints)]


def later(seconds, do):
    threading.Timer(seconds, do).start()


def free_port(kind=socket.SOCK_DGRAM):
    """Below those that a system gives out by itself: one of them can be somebody's a moment later."""
    while True:
        port = random.randrange(20000, 30000)
        with socket.socket(socket.AF_INET, kind) as s:
            try:
                s.bind(("127.0.0.1", port))
                return port
            except OSError:
                pass
