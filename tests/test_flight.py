"""The whole way, with the bridge of dji-mini4pro-mavlink2 and its made-up aircraft, over real sockets."""
import socket
import threading
import time
from fractions import Fraction

import numpy as np
import pytest
from dji_mini4pro_mavlink2.gcs import Station
from dji_mini4pro_mavlink2.sources import MockAircraft
from dji_mini4pro_mavlink2.vehicle import read
from dji_mini4pro_mavlink2.video import Rtp

from mavlink2_autonomy.detect import Thing
from mavlink2_autonomy.picture import Live
from mavlink2_autonomy.pilot import Mind, steer
from mavlink2_autonomy.vehicle import Ended, Vehicle
from test_gesture import UP


def port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Sky:
    def __init__(self, up=3.0):
        self.aircraft, self.feeding, self.change = MockAircraft(), True, {}
        self.aircraft.up, self.aircraft.motors = up, up > 0
        at = port()
        self.station = Station(("127.0.0.1", at), 40.0, None, self.aircraft)
        threading.Thread(target=self.station.run, daemon=True).start()
        threading.Thread(target=self._feed, daemon=True).start()
        self.vehicle = Vehicle(f"udpin:127.0.0.1:{at}")
        time.sleep(0.8)

    def _feed(self):
        while self.station.running:
            if self.feeding:
                self.station.update(read({**self.aircraft.telemetry(0), **self.change}, time.monotonic_ns()))
            time.sleep(1 / 18)

    def close(self):
        self.vehicle.close()
        self.station.close()


@pytest.fixture
def sky():
    s = Sky()
    yield s
    s.close()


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


def fly(sky, eyes, seconds=4.0, **k):
    return steer(sky.vehicle, eyes, Mind(eyes, **k), seconds, say=lambda text: None)


def hovers(sky):
    """Given back, and really standing still."""
    time.sleep(0.3)
    a = sky.aircraft
    before = a.north, a.east, a.yaw, a.up
    time.sleep(0.4)
    return a.mode == "GPS_ATTI" and sky.station.control.owner is None and (a.north, a.east, a.yaw, a.up) == before


def test_turns_to_the_person_and_gives_the_sticks_back(sky):
    assert fly(sky, Eyes(0.7), 2.5) == "the time is up"
    assert sky.aircraft.yaw > 10
    assert (sky.aircraft.north, sky.aircraft.east) == (0, 0)  # without a size it only turns
    assert hovers(sky)


def test_goes_nearer_when_the_person_is_small(sky):
    fly(sky, Eyes(0.5), 2.5, size=0.4)
    assert 0.3 < sky.aircraft.north < 1.5


def test_a_hand_held_up_ends_it(sky):
    eyes = Eyes(0.7)
    later(1.5, lambda: setattr(eyes, "joints", UP))
    assert fly(sky, eyes, 10) == "a hand was held up"
    assert hovers(sky)


def test_whoever_holds_the_remote_wins_for_good_and_we_know_it_soon(sky):
    at = []
    later(1.55, lambda: (sky.aircraft.action("release"), at.append(time.monotonic())))
    sky.vehicle.give_back, really = lambda: (at.append(time.monotonic()), really())[1], sky.vehicle.give_back
    assert "took over" in fly(sky, Eyes(0.7), 10)
    assert at[1] - at[0] < 0.4
    assert hovers(sky)


def test_a_landing_by_the_remote_is_left_alone(sky):
    later(1.5, lambda: sky.aircraft.action("land"))
    assert fly(sky, Eyes(0.7), 10) in ("it is not in the air any more", "the remote controller or the aircraft took over")
    time.sleep(0.5)
    assert sky.aircraft.mode == "AUTO_LANDING" or not sky.aircraft.motors


def test_no_news_of_the_aircraft_ends_it(sky):
    later(1.5, lambda: setattr(sky, "feeding", False))
    began = time.monotonic()
    assert "not known" in fly(sky, Eyes(0.7), 10)
    assert time.monotonic() - began < 9


def test_no_picture_stops_it_at_once_though_the_model_said_go(sky):
    eyes, yaw = Eyes(0.9), []
    later(1.5, lambda: setattr(eyes, "blind", True))
    later(2.5, lambda: yaw.append(sky.aircraft.yaw))
    later(3.2, lambda: yaw.append(sky.aircraft.yaw))
    assert fly(sky, eyes, 3.5) == "the time is up"
    assert yaw[0] == yaw[1] > 0


def test_the_person_gone_ends_it(sky):
    eyes = Eyes(0.7)
    later(1.5, lambda: setattr(eyes, "x", None))
    assert fly(sky, eyes, 10) == "the person is gone"
    assert hovers(sky)


def test_a_model_that_breaks_ends_it(sky):
    eyes = Eyes(0.7)
    later(1.5, lambda: setattr(eyes, "broken", True))
    assert "cannot see" in fly(sky, eyes, 10)
    assert hovers(sky)


def test_a_mistake_of_ours_gives_the_sticks_back_too(sky):
    mind = Mind(Eyes())
    mind.velocity = lambda now: 1 / 0
    with pytest.raises(ZeroDivisionError):
        steer(sky.vehicle, Eyes(), mind, 5, say=lambda text: None)
    assert hovers(sky)


def test_never_takes_off():
    s = Sky(up=0.0)
    try:
        assert "not in the air" in fly(s, Eyes(0.7), 2)
        assert not s.aircraft.motors
    finally:
        s.close()


def test_only_what_was_tried_is_steered(sky):
    sky.vehicle.autopilot = 12  # PX4
    with pytest.raises(Ended, match="never tried"):
        sky.vehicle.take()


def test_a_phone_that_only_shows_is_not_steered(sky):
    sky.change = {"real": None}
    time.sleep(0.3)
    assert "no control" in fly(sky, Eyes(0.7), 2)


def test_no_policy_gets_more_than_the_limit(sky):
    sky.vehicle.take()
    for _ in range(10):
        sky.vehicle.velocity(50, 0, 0, 500)
        time.sleep(0.05)
    forward, _, _, turn = sky.aircraft.wish
    assert forward == pytest.approx(1) and turn == pytest.approx(30, abs=0.01)
    sky.vehicle.velocity(float("nan"), 0, 0, 0)
    time.sleep(0.15)
    assert sky.aircraft.wish == (0, 0, 0, 0)
    sky.vehicle.give_back()


def test_the_picture_comes_through_and_only_the_newest_is_kept():
    import av
    at = port()
    live, rtp = Live(at), Rtp(("127.0.0.1", at))
    c = av.CodecContext.create("libx264", "w")
    c.width, c.height, c.pix_fmt, c.time_base, c.options = 320, 180, "yuv420p", Fraction(1, 30), {"tune": "zerolatency", "preset": "ultrafast", "g": "10"}
    late, n = [], 0
    try:
        for i in range(150):
            grey = 40 + i  # tells the pictures apart
            for p in c.encode(av.VideoFrame.from_ndarray(np.full((180, 320, 3), grey, np.uint8), format="bgr24")):
                rtp.picture(bytes(p), i * 33_333_333)
            time.sleep(1 / 30)
            if live.n > n and i > 100:
                n = live.n
                late.append(grey - live.picture.mean())
    finally:
        live.close()
    assert len(late) > 20
    assert np.median(late) < 4  # pictures behind
