"""From where a person is in the picture to a velocity. No network here, so it can be tested."""
from __future__ import annotations

import math

# Horizontal field of view of the live picture, near its middle. The lens is sold as 24 mm, which would be 73.
# Measured on a Mini 4 Pro on 2026-12-27: the live picture is as wide as the 16:9 photo (within 0.3 %), whose
# lens photogrammetry puts at 68.6 to 68.8; and the picture moves with the gimbal as if it were 68.0.
HFOV_DEG = 68.5
# Seen more steeply from above than this, nobody is approached. A person looks smaller again the nearer the aircraft is to being above
# them: from about 45 degrees on, "too small" would mean "go nearer" until it is there.
STEEP = 40.0
STILL = 0.0, 0.0, 0.0, 0.0


def clamp(v, limit):
    return max(-limit, min(limit, v))


class Follow:
    """Turns to keep the person in the middle and, when `size` is given, moves to keep them that big.

    A sighting without a size is only good for turning. Without a fresh one it asks for nothing, which stops the aircraft.
    It never searches.
    """

    def __init__(self, size=None, kp_yaw=0.6, max_yaw=25.0, kp_forward=1.5, max_forward=0.5, lost_s=0.5):
        self.size, self.kp_yaw, self.max_yaw = size, kp_yaw, max_yaw
        self.kp_forward, self.max_forward, self.lost_s = kp_forward, max_forward, lost_s
        self.seen, self.seen_at = None, -math.inf
        self.tilt = 0.0  # of the camera, degrees above the horizon. None: not known, so it goes no nearer

    def see(self, sighting, at: float):
        if sighting:
            self.seen, self.seen_at = sighting, at

    def forget(self):
        """Whom it saw last is no reason to go on. It takes a new sighting."""
        self.seen_at = -math.inf  # `seen` stays: another thread may be reading it

    def velocity(self, now: float):
        """(forward, right, up in m/s, yaw rate in degrees/s, clockwise)"""
        if now - self.seen_at > self.lost_s:
            return STILL
        x, y, size = self.seen
        angle = math.degrees(math.atan(2 * x * math.tan(math.radians(HFOV_DEG / 2))))
        yaw = 0.0 if abs(angle) < 1.5 else clamp(self.kp_yaw * angle, self.max_yaw)
        forward = 0.0
        # Distance goes as 1 / size. Moves only once it roughly faces the person.
        if self.size and size and abs(angle) < 10:
            error = self.size / size - 1
            forward = 0.0 if abs(error) < 0.08 else clamp(self.kp_forward * error, self.max_forward)
            down = None if self.tilt is None else math.degrees(math.atan(2 * y * math.tan(math.radians(HFOV_DEG / 2)))) - self.tilt
            if down is None or down > STEEP:
                forward = min(0.0, forward)
        return forward, 0.0, 0.0, yaw
