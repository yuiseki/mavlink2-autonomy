"""The same follower, unchanged, against PX4 and ArduPilot themselves. In order: on the ground first, landed last."""
import math
import statistics
import threading
import time

import pytest

from mavlink2_autonomy.follow import Follow
from mavlink2_autonomy.pilot import Mind, steer
from mavlink2_autonomy.vehicle import Ended, Vehicle, m
from simulators import PX4, ArduPilot
from stand_in import UP, Eyes, later
from world import SLACK_S, Relay, case, goes

pytestmark = pytest.mark.sitl


@pytest.fixture(scope="module", params=[ArduPilot, PX4], ids=lambda k: k.name)
def sim(request):
    s = request.param()
    yield s
    s.close()


@pytest.fixture
def vehicle(sim):
    """Hovering, in the hands of the pilot."""
    if sim.pilot.landed in (None, m.MAV_LANDED_STATE_ON_GROUND):
        sim.fly()
    sim.hold()
    v = Vehicle(sim.connect, simulator=True)
    yield v
    v.close()


def fly(vehicle, eyes, seconds=6.0, size=None):
    """At 1 m/s, the most there is, so that what we ask for is much more than what a simulator does by itself."""
    return steer(vehicle, eyes, Mind(eyes, follow=Follow(size, max_forward=1.0)), seconds, say=lambda text: None)


def middle(pairs):
    return tuple(statistics.median(x) for x in zip(*pairs))


def turned(before, after):
    return (after - before + 180) % 360 - 180


@case("F01")
def test_on_the_ground_it_is_left_alone(sim, case):
    v = Vehicle(sim.connect, simulator=True)
    try:
        with pytest.raises(Ended, match="not in the air"):
            v.take()
        assert not sim.pilot.armed
    finally:
        v.close()


def test_without_the_word_simulator_it_is_refused(sim, vehicle):
    vehicle.simulator = False
    assert "simulator only" in fly(vehicle, Eyes(0.7), 2)
    time.sleep(0.6)
    assert sim.pilot.mode == sim.HOLD


def test_turns_to_the_person_and_gives_it_back(sim, vehicle):
    p = sim.pilot
    yaw, north, east = p.yaw, p.north, p.east
    assert fly(vehicle, Eyes(0.7)) == "the time is up"
    assert 20 < turned(yaw, p.yaw) < 110  # clockwise, to the right
    if sim.steady:
        assert math.hypot(p.north - north, p.east - east) < 0.5  # it only turns
    time.sleep(1)
    assert p.mode == sim.HOLD


@pytest.mark.parametrize("size, sign", [(0.4, 1), (0.05, -1)], ids=["nearer", "back"])
def test_goes_along_its_nose_whichever_way_that_points(sim, vehicle, size, sign):
    p = sim.pilot
    ahead, aside = p.ahead, p.aside
    later(5, p.wanted.clear)
    fly(vehicle, Eyes(0.5), 11, size=size)
    ahead, aside = sign * (p.ahead - ahead), abs(p.aside - aside)
    if sim.steady:
        assert ahead == pytest.approx(9.5, abs=2)  # it needs a moment to begin and to speed up
        assert aside < 0.5
    else:
        assert ahead > 2
        assert middle(p.wanted[:200]) == pytest.approx((sign, 0), abs=0.1)


def test_a_hand_held_up_stops_it(sim, vehicle):
    eyes = Eyes(0.5)
    later(3, lambda: setattr(eyes, "joints", UP))
    assert fly(vehicle, eyes, 15, size=0.4) == "the sign to stop"
    sim.pilot.until(lambda: sim.pilot.mode == sim.HOLD and sim.pilot.speed < sim.calm, 5, "not still")


def test_no_picture_and_it_stands_still(sim, vehicle):
    """It would go on at 1 m/s, but sees for the first 4 s only."""
    p, eyes = sim.pilot, Eyes(0.5)
    went = [p.ahead]
    later(4, lambda: setattr(eyes, "blind", True))
    for t in 8, 13:
        later(t, lambda: (went.append(p.ahead), p.wanted.clear()))
    fly(vehicle, eyes, 14, size=0.4)
    assert went[1] - went[0] > 1.5
    if sim.steady:
        assert abs(went[2] - went[1]) < 0.5  # in 5 s
    else:
        assert middle(p.wanted[:20]) == pytest.approx((0, 0), abs=0.05)


class Trip:
    """A flight in a thread of its own, after A was followed for 2 s, with a link that can lose either direction."""

    def __init__(self, sim, vehicle, seconds=60):
        self.sim, self.vehicle, self.relay, self.eyes, self.said, self.why = sim, vehicle, Relay(vehicle), Eyes(0.5), [], None

        def run():
            self.why = steer(vehicle, self.eyes, Mind(self.eyes, 0.4), seconds, say=self.said.append)
        self.thread = threading.Thread(target=run, daemon=True)
        self.thread.start()
        end = time.monotonic() + 10
        while not any(v[1] > 0 for v in self.relay.velocities()):
            assert time.monotonic() < end, (self.why, self.said)
            time.sleep(0.02)
        time.sleep(2)
        self.zero = time.monotonic()

    def sleep_until(self, t):
        time.sleep(max(0.0, self.zero + t - time.monotonic()))

    def end(self, within):
        self.thread.join(within)
        assert not self.thread.is_alive(), "it goes on"
        return self.why

    def velocities(self, since, until=math.inf):
        return self.relay.velocities(self.zero + since, self.zero + until)

    def stays_ended(self, seconds=5):
        self.thread.join(0)
        after = time.monotonic()
        time.sleep(seconds)
        assert not self.relay.velocities(after) and not self.relay.commands(after)
        steered = [c for c in self.relay.commands() if c[1] == m.MAV_CMD_DO_SET_MODE and self.vehicle._ask(True)[1:] == c[2][:len(self.vehicle._ask(True)) - 1]]
        assert len(steered) == 1, "it took it again"

    def last(self, *kinds):
        return max(t for t, k, _ in self.relay.came if k in kinds)


@case("V03")
def test_three_seconds_without_pictures_end_it(sim, vehicle, case):
    trip = Trip(sim, vehicle)
    trip.eyes.blind = True
    trip.sleep_until(3)
    assert trip.thread.is_alive() and not goes(trip.velocities(0.5 + SLACK_S))
    trip.eyes.blind = False
    assert trip.end(3) == "the person is gone"
    trip.stays_ended()
    assert sim.pilot.mode == sim.HOLD


@case("L01")
def test_whether_it_flies_is_not_told_any_more(sim, vehicle, case):
    trip = Trip(sim, vehicle)
    trip.relay.down = lambda name, q: name != "EXTENDED_SYS_STATE"
    assert "EXTENDED_SYS_STATE" in trip.end(5)
    orders = [v[0] for v in goes(trip.relay.velocities())]
    assert orders[-1] - trip.last("EXTENDED_SYS_STATE") < 1 + 1 / 15 + SLACK_S
    trip.stays_ended()
    assert sim.pilot.mode == sim.HOLD


@case("L02")
def test_the_mode_is_not_told_any_more(sim, vehicle, case):
    """Nobody takes back what might be the pilot's by now, so it is said that it is not certain."""
    trip = Trip(sim, vehicle)
    trip.relay.down = lambda name, q: name not in ("HEARTBEAT", "CURRENT_MODE")
    assert "mode" in trip.end(6)
    orders = [v[0] for v in goes(trip.relay.velocities())]
    assert orders[-1] - trip.last("HEARTBEAT", "CURRENT_MODE") < 1.7 + 1 / 15 + SLACK_S
    assert any("NOT given back" in x for x in trip.said)
    trip.relay.down = lambda name, q: True
    trip.stays_ended()
    sim.hold()


@case("L09")
def test_velocities_that_do_not_arrive_do_not_go_on(sim, vehicle, case):
    """PX4 goes home by itself, ArduPilot stands still: neither goes on as it was told last."""
    trip = Trip(sim, vehicle)
    trip.relay.up = lambda name, a: name != "set_position_target_local_ned_send"
    trip.sleep_until(6)
    if sim.ALONE == sim.STEERED:
        assert sim.pilot.speed < sim.calm and trip.thread.is_alive()
        vehicle.landed = None  # enough seen: ends it
        trip.vehicle.at.clear()
        trip.end(8)
    else:
        assert "took over" in trip.end(3)
        assert sim.pilot.mode == sim.ALONE
        trip.stays_ended()
    sim.hold()


@case("L10")
def test_nothing_goes_either_way_for_eight_seconds(sim, vehicle, case):
    trip = Trip(sim, vehicle)
    trip.relay.up = trip.relay.down = lambda name, q: False
    trip.sleep_until(8)
    trip.relay.up = trip.relay.down = lambda name, q: True
    assert "not known" in trip.end(3)
    assert any("NOT given back" in x for x in trip.said)
    trip.stays_ended()
    assert sim.pilot.mode == sim.ALONE
    sim.hold()


@case("F11")
def test_the_pilot_takes_over_while_it_sees_nothing(sim, vehicle, case):
    trip = Trip(sim, vehicle)
    trip.eyes.blind = True
    trip.sleep_until(0.8)
    sim.mode(sim.HOLD)
    sim.pilot.until(lambda: sim.pilot.mode == sim.HOLD, 1.5, "not taken")
    trip.eyes.blind = False
    assert trip.end(3) in ("the remote controller or the aircraft took over", "the person is gone")
    trip.stays_ended()
    assert sim.pilot.mode == sim.HOLD


@case("F09")
def test_when_this_program_dies_each_does_what_the_readme_says(sim, vehicle, case):
    p = sim.pilot
    vehicle.take()
    for _ in range(45):
        vehicle.velocity(1, 0, 0, 0)
        time.sleep(0.066)
    assert p.speed > sim.calm
    vehicle.steering = False
    vehicle.close()  # not a word more
    time.sleep(6)
    assert p.mode == sim.ALONE, p.texts[-4:]
    if sim.ALONE == sim.STEERED:
        assert p.speed < sim.calm
    sim.hold()


@case("F05")
def test_what_the_pilot_chose_is_not_taken_from_them(sim, vehicle, case):
    later(3, sim.land)
    began = time.monotonic()
    why = fly(vehicle, Eyes(0.7), 15)
    assert why in ("the remote controller or the aircraft took over", "it is not in the air any more")
    assert time.monotonic() - began < 6.5
    sim.pilot.until(lambda: sim.pilot.mode == sim.LAND, 1.5, "not landing")  # its mode is told once a second to the pilot
    for _ in range(12):
        time.sleep(0.25)
        assert sim.pilot.mode == sim.LAND
    sim.pilot.until(lambda: not sim.pilot.armed, 90, "not landed")
