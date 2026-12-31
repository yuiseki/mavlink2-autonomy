"""What the made-up aircraft of the bridge cannot show: vehicles that tell their mode seldom."""
import time

import pytest

from mavlink2_autonomy.vehicle import KINDS, Ended, Vehicle, m, px4

HOLD, OFFBOARD, LAND = px4(4, 3), px4(6), px4(4, 6)


class Slow(Vehicle):
    """PX4 without a network. It tells its mode when `tell` says so."""

    def __init__(self):
        self.kind, self.autopilot, self.simulator = KINDS[m.MAV_AUTOPILOT_PX4], m.MAV_AUTOPILOT_PX4, True
        self.landed, self.mode, self.before, self.steering = m.MAV_LANDED_STATE_IN_AIR, OFFBOARD, HOLD, True
        self.at, self.acks, self.texts, self.sent, self.moved = {"mode": time.monotonic()}, {}, [], [], []
        self.plan = []

    def tell(self, after_s, mode):
        self.plan.append((time.monotonic() + after_s, mode))

    def velocity(self, *v):
        self.moved.append(v)
        for at, mode in self.plan:
            if time.monotonic() >= at:
                self.mode = mode
                self.at["mode"] = time.monotonic()

    def _send(self, *a):
        self.sent.append(a)
        self.plan.append((time.monotonic(), HOLD))


@pytest.fixture
def slow():
    return Slow()


def test_the_pilots_choice_that_is_not_known_yet_is_not_undone(slow):
    slow.tell(0.4, LAND)
    assert slow.give_back()
    assert slow.sent == []
    assert set(slow.moved) == {(0, 0, 0, 0)}  # it stood still while it waited


def test_still_ours_so_it_goes_back_to_what_it_was(slow):
    slow.tell(0.3, OFFBOARD)
    assert slow.give_back()
    assert [a[:4] for a in slow.sent] == [(m.MAV_CMD_DO_SET_MODE, m.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 4, 3)]


def test_one_that_lands_is_left_alone(slow):
    slow.landed = m.MAV_LANDED_STATE_LANDING
    assert slow.give_back()
    assert slow.sent == []


def test_not_a_word_any_more_and_nothing_is_certain(slow):
    assert not slow.give_back()


def ready(slow):
    slow.mode, slow.steering = HOLD, False
    slow.at["EXTENDED_SYS_STATE"] = time.monotonic() + 60
    return slow


def test_a_pilot_who_chooses_something_else_before_we_have_it_is_not_overruled(slow):
    """PX4 wants velocities for a second first. Much can happen in a second."""
    ready(slow).tell(0.4, LAND)
    with pytest.raises(Ended, match="something else"):
        slow.take()
    assert slow.sent == []


def test_asked_for_and_then_the_pilot_lands(slow):
    ready(slow)._send = lambda *a: (slow.sent.append(a), slow.tell(0.2, LAND))
    with pytest.raises(Ended, match="something else"):
        slow.take()
    assert len(slow.sent) == 1  # nothing after that
