"""The whole way, with the bridge of dji-mini4pro-mavlink2 and its made-up aircraft, over real sockets."""
import threading
import time
from fractions import Fraction

import numpy as np
import pytest
from dji_mini4pro_mavlink2.gcs import Station
from dji_mini4pro_mavlink2.sources import MockAircraft
from dji_mini4pro_mavlink2.vehicle import read
from dji_mini4pro_mavlink2.video import Rtp

from mavlink2_autonomy.picture import Live
from mavlink2_autonomy.pilot import Mind, steer
from mavlink2_autonomy.vehicle import KINDS, Ended, Vehicle
from stand_in import UP, Eyes, free_port, later


class Sky:
    def __init__(self, up=3.0):
        self.aircraft, self.feeding, self.change = MockAircraft(), True, {}
        self.aircraft.up, self.aircraft.motors = up, up > 0
        at = free_port()
        self.station = Station(("127.0.0.1", at), 40.0, None, self.aircraft)
        threading.Thread(target=self.station.run, daemon=True).start()
        threading.Thread(target=self._feed, daemon=True).start()
        self.vehicle = Vehicle(f"udpin:127.0.0.1:{at}")
        time.sleep(0.8)

    def _feed(self):
        while self.station.running:
            if self.feeding:
                self.station.update(read({**self.aircraft.telemetry(0), **(self.change() if callable(self.change) else self.change)}, time.monotonic_ns()))
            time.sleep(1 / 18)

    def close(self):
        self.vehicle.close()
        self.station.close()


@pytest.fixture
def sky():
    s = Sky()
    yield s
    s.close()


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


def wall(at_m, **sees):
    """`at_m` ahead, 40 degrees wide."""
    around = [60000] * 360
    for a in range(-20, 21):
        around[a % 360] = round(at_m * 1000)
    return {"Obstacles": {"interval": 1, "around": around, "age": 0}, "Avoidance": {**dict.fromkeys(("seesAhead", "seesRight", "seesBehind", "seesLeft"), True), **sees}}


def test_something_near_keeps_it_where_it_is(sky):
    said = []
    sky.change = wall(1.9)
    time.sleep(0.5)
    eyes = Eyes(0.55)
    assert steer(sky.vehicle, eyes, Mind(eyes, size=0.4), 2.5, say=said.append) == "the time is up"
    assert (sky.aircraft.north, sky.aircraft.east) == (0, 0)
    assert sky.aircraft.yaw > 1  # it may still look at the person
    assert [x for x in said if "1.9 m" in x] and len(said) == 2  # said once
    assert hovers(sky)


def test_it_comes_to_rest_more_than_two_metres_before_a_wall(sky):
    """The wall stands still, so the aircraft sees it come nearer. This one brakes sooner than REACT_S, so it
    stands farther away than it might: 2.76 m on 2026-12-31."""
    sky.change = lambda: wall(3.2 - sky.aircraft.north)
    fly(sky, Eyes(0.5), 7, size=0.6)  # 0.5 m/s for 7 s would be 3.5 m
    assert 2.3 < 3.2 - sky.aircraft.north < 3


def test_without_knowing_the_tilt_of_the_camera_it_goes_no_nearer(sky):
    sky.change = {"GimbalAttitude": None}
    time.sleep(1.2)
    fly(sky, Eyes(0.5), 2.5, size=0.4)
    assert sky.aircraft.north == 0


@pytest.mark.parametrize("lookout", [False, True])
def test_where_the_sensors_are_off_it_goes_only_with_somebody_looking_out(sky, lookout):
    sky.vehicle.lookout, sky.change = lookout, wall(60, seesAhead=False)
    time.sleep(0.5)
    fly(sky, Eyes(0.5), 2.5, size=0.4)
    assert (sky.aircraft.north > 0.3) == lookout


def test_a_hand_held_up_ends_it(sky):
    eyes = Eyes(0.7)
    later(1.5, lambda: setattr(eyes, "joints", UP))
    assert fly(sky, eyes, 10) == "the sign to stop"
    assert hovers(sky)


def test_whoever_holds_the_remote_wins_for_good_and_we_know_it_soon(sky):
    at = []
    later(1.55, lambda: (sky.aircraft.action("release"), at.append(time.monotonic())))
    sky.vehicle.give_back, really = lambda: (at.append(time.monotonic()), really())[1], sky.vehicle.give_back
    assert "took over" in fly(sky, Eyes(0.7), 10)
    assert at[1] - at[0] < 0.4
    assert hovers(sky)


def test_the_mode_is_asked_for_often_though_all_is_known_at_once(monkeypatch):
    """Known at once means that everything came with the first heartbeat, once. Without asking, a takeover shows a second late."""
    monkeypatch.setattr(Vehicle, "silent", None)
    sky = Sky()
    try:
        times = set()
        end = time.monotonic() + 1
        while time.monotonic() < end:
            times.add(sky.vehicle.at.get("mode"))
            time.sleep(0.005)
        assert len(times) > 8
    finally:
        sky.close()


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
    sky.vehicle.kind = None
    with pytest.raises(Ended, match="never tried"):
        sky.vehicle.take()
    for kind in KINDS.values():
        if not kind.real:
            sky.vehicle.kind = kind
            with pytest.raises(Ended, match="simulator only"):
                sky.vehicle.take()
    assert sky.aircraft.mode == "GPS_ATTI"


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
    at = free_port()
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
