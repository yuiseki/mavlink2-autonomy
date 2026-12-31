"""W of docs/SIMULATION_PLAN.ja.md: wind and braking, on a clock of our own. The speed is off by a constant instead of a real wind."""
import collections
import math

import pytest

from mavlink2_autonomy import vehicle as program
from mavlink2_autonomy.pilot import Mind
from mavlink2_autonomy.vehicle import KINDS, Vehicle, m
from world import Model, Picture, case, person, record

DT, SEES_HZ, STEERS_HZ, TELLS_HZ = 1 / 600, 20, 15, 10


class Plane:
    """Somebody walks away ahead of it, always as small, so it always wants to go at 0.5 m/s; and there is a wall, or a post, that
    has nothing to do with them. From a distance being measured to the aircraft beginning to brake pass `react` seconds in all, the
    age of the distances included, and it brakes with `brake`."""

    def __init__(self, monkeypatch, wall=6.0, post=None, off=0.0, side=0.0, over=0.0, react=1.2, brake=1.0):
        self.now = 1000.0
        monkeypatch.setattr(program, "time", self)
        self.wall, self.post, self.off, self.side, self.over, self.brake = wall, post, off, side, over, brake
        self.late = react - 1 / TELLS_HZ - 1 / STEERS_HZ
        v = self.program = Vehicle.__new__(Vehicle)
        v.reset()
        v.kind, v.lookout, v.lock, v.link, v.system, v.component = KINDS[m.MAV_AUTOPILOT_GENERIC], False, __import__("threading").Lock(), self, 1, 1
        v.at = {}
        self.mav, self.orders, self.track = self, collections.deque(), []
        self.x = self.y = self.v = 0.0
        self.asked = 0.0
        self.mind, self.n = Mind(Model(), 0.4), 0

    def monotonic(self):
        return self.now

    def set_position_target_local_ned_send(self, *a):
        self.asked = a[8]
        self.orders.append((self.now + self.late, a[8]))

    def distances(self):
        out = []
        for i in range(72):
            a, d = math.radians(i * 5), math.inf
            if self.wall is not None and math.cos(a) > 0.05:
                d = (self.wall - self.x) / math.cos(a)
            if self.post:
                n, e = self.post[0] - self.x, self.post[1] - self.y
                r = math.hypot(n, e)
                if abs((math.degrees(math.atan2(e, n)) - i * 5 + 180) % 360 - 180) <= 2.5 + math.degrees(math.asin(min(1, 0.1 / r))):
                    d = min(d, r - 0.1)
            d = max(0.0, d + self.over)
            out.append(int(d * 100) if d <= 12 else 1201)
        return out

    def fly(self, seconds, wind=lambda plane: None):
        real, steps = 0.0, round(seconds / DT)
        every = lambda k, hz: k % round(1 / hz / DT) == 0
        for k in range(steps):
            self.now += DT
            wind(self)
            if every(k, TELLS_HZ):
                self.program.see_around(m.MAVLink_obstacle_distance_message(0, 4, self.distances(), 5, 0, 1200, 0, 0, m.MAV_FRAME_BODY_FRD))
                self.program.at["OBSTACLE_DISTANCE"] = self.now
            if every(k, SEES_HZ):
                self.n += 1
                self.mind.see(Picture([person()], self.now, self.n), self.now)
            if every(k, STEERS_HZ):
                self.program.velocity(*self.mind.velocity(self.now))
            while self.orders and self.orders[0][0] <= self.now:
                real = self.orders.popleft()[1]
            want = real + self.off if real > 1e-3 else 0.0
            self.v += max(-self.brake * DT, min(self.brake * DT, want - self.v))
            self.x += self.v * DT
            self.y += self.side * DT
            self.track.append((self.now - 1000, self.x, self.y, self.v, self.asked))
        return self

    @property
    def room(self):
        """The least there ever was before the wall."""
        return self.wall - max(p[1] for p in self.track)

    def went_from(self, distance):
        """How far it still went after it was this near to the wall."""
        return max(p[1] for p in self.track) - (self.wall - distance)

    def stopped(self):
        """When it came to rest for good."""
        return next((t for t, x, y, v, a in reversed(self.track) if v > 0.005), None)

    def note(self, case, **more):
        record(case, vehicle="Plane", settings=dict(wall=self.wall, post=self.post, off=self.off, side=self.side, over=self.over, late=self.late, brake=self.brake),
               track=[tuple(round(v, 3) for v in p) for p in self.track[::60]], **more)


@pytest.fixture
def plane(monkeypatch):
    return lambda **k: Plane(monkeypatch, **k)


@case("W01")
def test_without_wind_it_stops_two_metres_before_the_wall_and_stays_there(plane, case):
    p = plane().fly(40)
    p.note(case, room=p.room)
    assert 2.0 <= p.room < 3.0
    first = next(i for i, q in enumerate(p.track) if q[0] > 5 and q[4] == 0)
    assert all(q[4] == 0 for q in p.track[first:])


@case("W02")
def test_with_both_errors_against_it_two_metres_are_left(plane, case):
    p = plane(off=0.1, over=0.2).fly(40)
    p.note(case, room=p.room, went=p.went_from(2.9))
    assert p.went_from(2.9) <= 0.9


@case("W03")
def test_a_wind_from_ahead_leaves_more(plane, case):
    with_it, against = plane(off=0.1, over=0.2).fly(40), plane(off=-0.1, over=0.2).fly(40)
    against.note(case, room=against.room, other=with_it.room)
    assert against.room > with_it.room


@case("W04")
def test_a_wind_that_turns_on_the_way(plane, case):
    def turns(q):
        q.off = 0.1 if q.wall - q.x <= 4 else -0.1
    p = plane(over=0.2).fly(40, turns)
    p.note(case, room=p.room)
    assert p.room >= 2


def under(p):
    """When it was first nearer than 2 m, and by how much in the end."""
    return next((round(q[0], 2) for q in p.track if p.wall - q[1] < 2), None), round(max(0.0, 2 - p.room), 3)


@case("W05-0.2", "W05-0.4")
def test_explore_more_wind_than_is_in_the_sum(plane, case):
    p = plane(off=float(case[4:]), over=0.2).fly(40)
    p.note(case, room=p.room, under=under(p))


@case("W06-left", "W06-right")
def test_explore_wind_from_the_side_and_a_post(plane, case):
    side = 0.3 if case.endswith("right") else -0.3

    def blows(q):
        q.side = side if q.now - 1000 < 2 else 0.0
    p = plane(wall=None, post=(3.0, 1.2)).fly(20, blows)
    nearest = min(math.hypot(3 - x, 1.2 - y) - 0.1 for _, x, y, _, _ in p.track)
    p.note(case, nearest=nearest, slower_from=next((t for t, *_, a in p.track if t > 0.5 and a < 0.499), None))


@case("W07-1.5", "W07-2.0")
def test_explore_a_later_brake(plane, case):
    late = float(case[4:])
    p, base = plane(off=0.1, over=0.2, react=late).fly(40), plane(off=0.1, over=0.2).fly(40)
    p.note(case, room=p.room, farther=base.room - p.room, speed_times_delay=0.6 * (late - 1.2))


@case("W08-0.8", "W08-0.5")
def test_explore_a_weaker_brake(plane, case):
    p = plane(off=0.1, over=0.2, brake=float(case[4:])).fly(40)
    p.note(case, room=p.room, under=under(p), stopped=p.stopped())
