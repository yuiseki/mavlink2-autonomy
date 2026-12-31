"""Puts seeing, deciding and steering together."""
from __future__ import annotations

import threading
import time

from .follow import STILL, Follow
from .gesture import Raised
from .one import One
from .vehicle import Ended


class Mind:
    """From pictures to a velocity. `stop` is set by the sign and stays."""

    def __init__(self, detector, size=None, one=None, follow=None, raised=None):
        self.one, self.follow, self.raised = one or One(detector), follow or Follow(size), raised or Raised()
        self.stop, self.sighting = False, None

    def see(self, picture, at: float):
        self.sighting = self.one.find(picture, at)
        self.follow.see(self.sighting, at)
        if self.one.doubt:
            self.follow.forget()
        thing = self.one.thing
        self.stop |= self.raised.see(thing and thing.joints, at)

    def velocity(self, now: float):
        return STILL if self.stop else self.follow.velocity(now)


def steer(vehicle, live, mind: Mind, seconds: float, say=print, hz=15):
    """Follows until the time is up, the sign, the loss of the person, or somebody takes over. Always ends with the aircraft hovering
    and the sticks given back. Returns why it ended."""
    running, blocked = [True], None
    failed = []

    def look():
        n = live.n
        try:
            while running[0]:
                if got := live.next(n):
                    n, picture, at = got
                    mind.see(picture, at)
        except Exception as e:  # a picture that breaks the model must end the steering, not only this thread
            failed.append(e)

    eyes = threading.Thread(target=look, daemon=True)
    eyes.start()
    try:
        vehicle.take()
        say("Steering. The remote controller stops it at any moment.")
        end = time.monotonic() + seconds
        while True:
            now = time.monotonic()
            vehicle.check()
            if failed:
                raise Ended(f"cannot see any more: {failed[0]!r}")
            if mind.stop:
                raise Ended("the sign to stop")
            if mind.one.gone:
                raise Ended("the person is gone")
            if now >= end:
                raise Ended("the time is up")
            mind.follow.tilt = vehicle.camera_tilt
            vehicle.velocity(*mind.velocity(now))
            if vehicle.blocked != blocked and vehicle.blocked and (blocked is None or blocked[:9] != vehicle.blocked[:9]):
                say(f"Stays where it is: {vehicle.blocked}.")
            blocked = vehicle.blocked
            time.sleep(1 / hz)
    except Ended as e:
        return str(e)
    finally:
        running[0] = False
        if not vehicle.give_back():
            say("NOT given back for certain. Use the remote controller.")
        eyes.join(1)
