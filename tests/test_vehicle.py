"""What the made-up aircraft of the bridge cannot show: vehicles that tell their mode seldom."""
import math
import random
import time

import pytest

from mavlink2_autonomy.vehicle import BRAKE, DISTANCE_ERR_M, KINDS, MAX_SPEED, REACT_S, SPEED_ERR, STOP_M, Ended, Vehicle, m, px4

HOLD, OFFBOARD, LAND = px4(4, 3), px4(6), px4(4, 6)


class Slow(Vehicle):
    """PX4 without a network. It tells its mode when `tell` says so."""

    def __init__(self):
        self.kind, self.autopilot, self.simulator = KINDS[m.MAV_AUTOPILOT_PX4], m.MAV_AUTOPILOT_PX4, True
        self.landed, self.mode, self.before, self.steering = m.MAV_LANDED_STATE_IN_AIR, OFFBOARD, HOLD, True
        self.at, self.acks, self.texts, self.sent, self.moved = {"mode": time.monotonic()}, {}, [], [], []
        self.plan = []
        self.reset()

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


def told_message(cm):
    return told(Slow(), cm).around


def told(slow, cm, age=0.0, keep=False, **change):
    """OBSTACLE_DISTANCE with `cm` by direction, free elsewhere."""
    distances = [1201] * 72
    for a, d in cm.items():
        distances[a // 5] = d
    slow.lookout, slow.stood = False, None
    slow.orders.clear()
    if not keep:
        slow.last = (math.inf,) * 72
    q = m.MAVLink_obstacle_distance_message(0, 4, distances, 5, 0, 1200, 0, 0, m.MAV_FRAME_BODY_FRD)
    for k, v in change.items():
        setattr(q, k, v)
    slow.see_around(q)
    slow.at["OBSTACLE_DISTANCE"] = time.monotonic() - age
    return slow


@pytest.mark.parametrize("way, a", [((1, 0), 0), ((0, 1), 90), ((-1, 0), 180), ((0, -1), 270), ((1, -1), 315)])
def test_only_what_is_in_the_way_counts(slow, way, a):
    limit, why = told(slow, {(a + 40) % 360: 190}).room(*way)
    assert limit == 0 and "1.9 m" in why
    assert told(slow, {(a + 60) % 360: 190, (a + 180) % 360: 30}).room(*way) == (math.inf, None)
    assert told(slow, {a: 30}).room(0, 0) == (math.inf, None)


@pytest.mark.parametrize("a", [50, 60, 75, 285, 300])
def test_what_it_would_brush_against_counts_too(slow, a):
    """0.6 m away at 50 degrees is 0.46 m beside the way: no wide angle, but no room either."""
    assert told(slow, {a: 60}).room(1, 0)[0] == 0
    assert told(slow, {a: 60}).room(-1, 0)[0] == math.inf  # and it may go away from it


@pytest.mark.parametrize("d", [2.4, 2.7, 3.0, 3.5, 4.1])
def test_it_can_always_still_stop(slow, d):
    """LeanControlTheory, stop_safe_iff and kick_limit_iff: at the greatest speed allowed, and with both errors against it, it
    comes to rest STOP_M before it."""
    v = told(slow, {0: round(d * 100)}).room(1, 0)[0] + SPEED_ERR
    assert v * REACT_S + v * v / (2 * BRAKE) == pytest.approx(d - DISTANCE_ERR_M - STOP_M, abs=1e-6)
    assert told(slow, {0: 230}).room(1, 0)[0] == 0  # nothing is left for the errors


def test_what_it_was_asked_before_is_still_to_come(slow):
    """At 0.5 m/s for a second, and then a wall: there is less room than for one that stands still."""
    told(slow, {0: 285})
    standing = slow.room(1, 0)[0]
    now = time.monotonic()
    slow.orders.extend((now - 1 + n / 15, 0.5) for n in range(16))
    assert slow.coming() == pytest.approx(0.5 + SPEED_ERR * REACT_S, abs=0.03)
    assert slow.room(1, 0)[0] < standing


def test_after_a_stop_it_does_not_creep_on(slow):
    assert told(slow, {0: 230}).room(1, 0)[0] == 0
    for d, goes in (250, False), (259, False), (261, True), (245, True):
        slow.see_around(told_message({0: d}))
        assert (slow.room(1, 0)[0] > 0) == goes, d


def test_news_that_stop_do_not_take_away_what_was_there(slow):
    """A reviewer found it: with a lookout, 0.8 m ahead held it back only as long as it was told anew."""
    for later in (dict(cm={}, age=0.6), dict(cm=dict.fromkeys(range(0, 360, 5), 0xFFFF)), dict(cm={}, max_distance=50)):
        told(slow, {0: 80}).lookout = True
        assert slow.room(1, 0)[0] == 0
        if "age" in later:
            slow.at["OBSTACLE_DISTANCE"] -= 0.6
        else:
            told(slow, later.pop("cm"), keep=True, **later).lookout = True
        limit, why = slow.room(1, 0)
        assert limit == 0 and "0.8 m" in why
        told(slow, {}, keep=True).lookout = True  # seen to be free
        assert slow.room(1, 0) == (math.inf, None)


def test_a_lookout_may_go_on_when_nothing_near_was_there(slow):
    told(slow, {0: 500, 180: 500}, age=0.6).lookout = True
    assert slow.room(1, 0) == (math.inf, None)


@pytest.mark.parametrize("reach, v", [(100, 0), (200, 0), (300, None), (1200, math.inf)])
def test_nothing_within_reach_is_no_more_than_that(slow, reach, v):
    """A reviewer found it: free for 1 m was free."""
    told(slow, {}, max_distance=reach, distances=[reach + 1] * 72)
    limit, why = slow.room(1, 0)
    assert limit == v if v is not None else 0 < limit < 0.8
    assert limit or "1.0 m" in why or "2.0 m" in why


def test_knowing_less_never_makes_it_faster(slow):
    """Anything can go missing: some directions, the reach, the news as a whole. The speed allowed does not grow by it."""
    dice, faster = random.Random(1), 0
    for n in range(3000):
        cm = {dice.randrange(72) * 5: dice.randrange(1201) for _ in range(dice.randrange(5))}
        told(slow, cm).lookout = look = dice.random() < 0.5
        way = math.cos(a := dice.random() * 7), math.sin(a)
        before = min(MAX_SPEED, slow.room(*way)[0])
        reach, blind = dice.choice((100, 250, 600, 1200)), dice.random()
        less = [0xFFFF if dice.random() < blind else d if d <= reach else reach + 1 for d in slow.around.distances]
        told(slow, {}, keep=True, age=dice.choice((0, 0.6)), max_distance=reach, distances=less).lookout = look
        after = min(MAX_SPEED, slow.room(*way)[0])
        assert after <= before, (n, cm, way, look, reach)
        faster += before > after
    assert faster > 300  # and it was a test


def test_touching_is_near_and_unknown_is_not_free(slow):
    assert "0.0 m" in told(slow, {0: 0}).room(1, 0)[1]
    for case in (dict(cm={10: 0xFFFF}), dict(cm={}, age=0.7), dict(cm={}, frame=m.MAV_FRAME_GLOBAL)):
        limit, why = told(slow, **case).room(1, 0)
        assert limit == 0 and "do not see" in why
    assert "1.0 m" in told(slow, {10: 0xFFFF, 0: 100}).room(1, 0)[1]
    assert "do not see" in told(slow, {}, increment=1).room(-1, 0)[1]  # they end at 71 degrees
    slow.lookout = True
    assert slow.room(-1, 0) == (math.inf, None)


def test_a_distance_that_stays_the_same_while_it_moves_is_not_believed(slow):
    """Nothing in the message tells a wall that stays from news that stopped (recoverable_iff_determines). Moving towards it does."""
    told(slow, {0: 399})
    told(slow, {0: 400}).way += 0.4
    assert slow.room(1, 0)[0] > 0
    slow.way += 0.2
    assert slow.room(1, 0)[0] == 0
    slow.see_around(told(slow, {0: 400, 180: 500}, keep=True).around)  # what is behind it is no news of what is ahead
    assert slow.room(1, 0)[0] == 0
    told(slow, {}).way += 50  # nothing in sight is the same all the way, and stays allowed
    assert slow.room(1, 0)[0] == math.inf


def test_who_never_told_a_distance_is_not_held_back(slow):
    slow.around = None
    assert slow.room(1, 0) == (math.inf, None)


def test_a_sensor_turned_on_its_mount(slow):
    assert "1.0 m" in told(slow, {0: 100}, angle_offset=90.0).room(0, 1)[1]
    assert told(slow, {0: 190}, angle_offset=90.0).room(1, 0)[0] == math.inf
