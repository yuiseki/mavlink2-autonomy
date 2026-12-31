"""The stage for docs/SIMULATION_PLAN.ja.md: made-up pictures, a link that can lose either direction, and a log of all that happened."""
from __future__ import annotations

import json
import math
import pathlib
import subprocess
import threading
import time

import numpy as np
import pytest

from dji_mini4pro_mavlink2.gcs import Station
from dji_mini4pro_mavlink2.sources import MockAircraft
from dji_mini4pro_mavlink2.vehicle import read
from mavlink2_autonomy.detect import Thing
from mavlink2_autonomy.picture import Live
from mavlink2_autonomy.pilot import Mind, steer
from mavlink2_autonomy.vehicle import Vehicle, m
from stand_in import free_port

OUT = pathlib.Path(__file__).resolve().parents[1] / "out/simulation"
WIDE, HIGH, A = 1000, 600, (450, 200, 550, 400)
# How much later than the clock says a real-time run may be seen to react. The control cycle was at most 19 ms late without any fault, with 8
# runs at once, on 2026-12-31; the rest is for slower machines. See
# docs/SIMULATION_RESULTS.ja.md. Not one of the limits under test.
SLACK_S = 0.2


def case(*ids):
    """The numbers of the plan are the names of the tests. "X01-left" is a variation of X01."""
    return pytest.mark.parametrize("case", ids)


def person(box=A, score=0.9, joints=None, kind="person"):
    return Thing(kind, score, box, joints)


def moved(box, dx=0, dy=0):
    return box[0] + dx, box[1] + dy, box[2] + dx, box[3] + dy


class Picture:
    """What is on it is written on it. `shot`: when it was taken, which the program is not told."""

    def __init__(self, things, shot=0.0, n=0):
        self.things, self.shot, self.n, self.shape = things, shot, n, (HIGH, WIDE, 3)


class Model:
    """Finds what is written on the picture. It can be slow, and it can break."""

    def __init__(self):
        self.until, self.broken, self.log = 0.0, False, []

    def find(self, picture):
        began = time.monotonic()
        while time.monotonic() < self.until:
            time.sleep(0.005)
        self.log.append((began, time.monotonic(), picture.n, picture.shot))
        if self.broken:
            raise RuntimeError("model")
        return list(picture.things)


class Camera(Live):
    """The program's own class for the newest picture, without the network: `things` 20 times a second while it is `on`."""

    def __init__(self, hz=20):
        self.picture, self.at, self.n = None, 0.0, 0
        self.fresh, self.running, self.on, self.things, self.hz, self.again = threading.Condition(), True, True, [person()], hz, None
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while self.running:
            if self.on:
                self.push(self.again or Picture(self.things, time.monotonic(), self.n + 1))
            time.sleep(1 / self.hz)

    def push(self, picture):
        with self.fresh:
            self.picture, self.at, self.n = picture, time.monotonic(), self.n + 1
            self.fresh.notify_all()


class Relay:
    """Between the program and its connection. `down` and `up` get (name, message or arguments) and say whether it goes through;
    `edit` may change what comes down. Both sides are logged: what was made, and what arrived."""

    def __init__(self, vehicle):
        self.real, vehicle.link = vehicle.link, self
        self.down, self.up, self.edit = lambda name, q: True, lambda name, a: True, lambda q: None
        self.made, self.came = [], []  # (when, name, arguments, did it get through); (when, name, message)
        self.mav = self

    def recv_match(self, **k):
        q = self.real.recv_match(**k)
        if q is None or q.get_type() == "BAD_DATA":
            return q
        if not self.down(q.get_type(), q):
            return None
        self.edit(q)
        self.came.append((time.monotonic(), q.get_type(), q))
        return q

    def close(self):
        self.real.close()

    def __getattr__(self, name):
        send = getattr(self.real.mav, name)

        def through(*a):
            ok = self.up(name, a)
            self.made.append((time.monotonic(), name, a, ok))
            if ok:
                send(*a)
        return through

    # What the log says

    def velocities(self, since=0.0, until=math.inf):
        """(when, forward, right, up, turn)"""
        return [(t, a[8], a[9], -a[10], a[15]) for t, name, a, _ in list(self.made) if name == "set_position_target_local_ned_send" and since <= t < until]

    def commands(self, since=0.0):
        return [(t, a[2], a[4:]) for t, name, a, _ in list(self.made) if name == "command_long_send" and since <= t and a[2] != m.MAV_CMD_SET_MESSAGE_INTERVAL]


def goes(velocities):
    return [v for v in velocities if any(abs(x) > 1e-9 for x in v[1:])]


def shifts(velocities):
    return [v for v in velocities if any(abs(x) > 1e-9 for x in v[1:4])]


def record(case, **what):
    OUT.mkdir(parents=True, exist_ok=True)
    rev = subprocess.run(["git", "describe", "--always", "--dirty"], capture_output=True, text=True, cwd=OUT).stdout.strip()
    (OUT / f"{case}.json").write_text(json.dumps({"case": case, "version": rev, "date": time.strftime("%Y-%m-%d %H:%M:%S"), **what}, ensure_ascii=False, default=str))


class World:
    """The bridge with its made-up aircraft, the program, and everything that can go wrong between them."""

    def __init__(self, up=3.0, lookout=False, size=0.4):
        self.aircraft, self.sensors, self.running, self.said, self.why, self.truth = MockAircraft(), None, True, [], None, []
        self.aircraft.up, self.aircraft.motors = up, up > 0
        at = free_port()
        self.station = Station(("127.0.0.1", at), 40.0, None, self.aircraft)
        self.station.interval[1, m.MAVLINK_MSG_ID_OBSTACLE_DISTANCE] = 0.1
        threading.Thread(target=self.station.run, daemon=True).start()
        threading.Thread(target=self._fly, daemon=True).start()
        self.vehicle = Vehicle(f"udpin:127.0.0.1:{at}", lookout=lookout)
        self.relay, self.camera, self.model = Relay(self.vehicle), Camera(), Model()
        self.mind = Mind(self.model, size)
        self.done, self.zero, self.settings = threading.Event(), None, dict(up=up, lookout=lookout, size=size)
        time.sleep(0.6)

    def _fly(self):
        free = {"interval": 1, "around": [60000] * 360, "age": 0}, dict.fromkeys(("seesAhead", "seesRight", "seesBehind", "seesLeft"), True)
        while self.running:
            t = {**self.aircraft.telemetry(0), "Obstacles": free[0], "Avoidance": free[1]}
            self.station.update(read(t, time.monotonic_ns()))
            a = self.aircraft
            self.truth.append((time.monotonic(), a.north, a.east, math.hypot(a.vn, a.ve), a.mode))
            time.sleep(1 / 18)

    def start(self, seconds=60.0, follows=True):
        """Steering begins. t = 0 is 2 s after it was seen to go forward."""
        self.steers_since = None

        def say(text):
            self.said.append(text)
            self.steers_since = self.steers_since or time.monotonic()

        def run():
            self.why = steer(self.vehicle, self.camera, self.mind, seconds, say=say)
            self.ended_at = time.monotonic()
            self.done.set()
        threading.Thread(target=run, daemon=True).start()
        if follows:
            end = time.monotonic() + 6
            while not any(v[1] > 0 for v in self.relay.velocities()):
                assert time.monotonic() < end and not self.done.is_set(), (self.why, self.said)
                time.sleep(0.01)
            time.sleep(2)
        self.zero = time.monotonic()
        return self.zero

    def sleep_until(self, t):
        time.sleep(max(0.0, self.zero + t - time.monotonic()))

    def velocities(self, since=0.0, until=math.inf):
        """Asked for between these seconds after t = 0."""
        return self.relay.velocities(self.zero + since, self.zero + until)

    def end(self, within):
        assert self.done.wait(max(0.01, within)), "it goes on"
        return self.why

    @property
    def gave_up_at(self):
        """When it asked to be rid of the sticks. That they are gone is only known after an answer."""
        return self.relay.commands()[-1][0]

    def stays_ended(self, seconds=5.0):
        """And never begins again, takes off or lands."""
        assert self.done.is_set()
        after = self.ended_at
        time.sleep(max(0.0, after + seconds - time.monotonic()))
        assert not self.relay.velocities(after)
        assert not self.relay.commands(after)
        assert not self.vehicle.steering

    def close(self, case):
        r = self.relay
        if self.zero and not self.done.is_set():  # the test saw enough
            self.relay.up = self.relay.down = lambda name, q: True
            self.mind.stop = True
            self.done.wait(12)
        self.camera.running = False
        takes = [c for c in r.commands() if c[1] == m.MAV_CMD_NAV_GUIDED_ENABLE and c[2][0] == 1]
        others = [c for c in r.commands() if c[1] != m.MAV_CMD_NAV_GUIDED_ENABLE]
        t0 = self.zero or 0
        record(case, vehicle="MockAircraft", settings=self.settings, why=self.why, said=self.said, velocities=[[round(x - (t0 if n == 0 else 0), 3) for n, x in enumerate(v)] for v in r.velocities()],
               arrived=sum(ok for *_, ok in r.made), made=len(r.made), commands=[(round(t - t0, 3), c, p) for t, c, p in r.commands()],
               acks=[(round(t - t0, 3), q.command, q.result) for t, k, q in r.came if k == "COMMAND_ACK"],
               truth=[(round(t - t0, 3), round(n, 3), round(e, 3), round(v, 3), mode) for t, n, e, v, mode in self.truth],
               model=[(round(b - t0, 3), round(d - t0, 3), n, round(s - t0, 3)) for b, d, n, s in self.model.log])
        self.running = False
        self.vehicle.close()
        self.station.close()
        assert len(takes) <= 1, "it took the sticks again"
        assert not others, f"it asked for something else: {others}"


def around(front=None, behind=None, reach=1200, elsewhere=None):
    """72 distances in cm."""
    d = [reach + 1 if elsewhere is None else elsewhere] * 72
    if front is not None:
        d[70:], d[:3] = [front] * 2, [front] * 3
    if behind is not None:
        d[34:39] = [behind] * 5
    return d


def tells(make):
    """An `edit` that puts these distances into every message: make() -> (distances, reach)."""
    def edit(q):
        if q.get_type() == "OBSTACLE_DISTANCE":
            q.distances, q.max_distance = make()
    return edit


