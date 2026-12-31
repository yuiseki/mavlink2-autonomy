"""V, D, X, L and F of docs/SIMULATION_PLAN.ja.md with the bridge, its made-up aircraft and real sockets, in real time."""
import time

import pytest

from test_gesture import UP, body, wide
from world import A, SLACK_S, Picture, World, around, case, goes, moved, person, shifts, tells

CYCLE_S = 1 / 15
MODES = "HEARTBEAT", "CURRENT_MODE"
B_AWAY = moved(A, -300)


@pytest.fixture
def world(case, request):
    w = World(**getattr(request, "param", {}))
    yield w
    w.close(case)


with_lookout = pytest.mark.parametrize("world", [dict(lookout=True)], indirect=True, ids=["lookout"])
with_or_without = pytest.mark.parametrize("world", [dict(lookout=False), dict(lookout=True)], indirect=True, ids=["alone", "lookout"])


def still(w, since, until):
    """Not one velocity but zero, and there were some."""
    v = w.velocities(since, until)
    assert len(v) > (until - since) * 8 and not goes(v), goes(v)[:3]


def no_shift(w, since, until=1e9):
    assert not shifts(w.velocities(since, until)), shifts(w.velocities(since, until))[:3]


# Pictures


@case("V03")
def test_three_seconds_without_pictures_end_it(world, case):
    t0 = world.start()
    world.camera.on = False
    world.sleep_until(3)
    assert not world.done.is_set()
    still(world, 0.5 + SLACK_S, 3)
    world.camera.on = True
    assert world.end(1) == "the person is gone"
    assert world.gave_up_at - t0 < 3 + 0.1 + SLACK_S
    world.stays_ended()


@case("V04")
def test_after_a_short_gap_it_goes_on_with_the_same_person(world, case):
    world.start()
    world.camera.on = False
    world.sleep_until(0.8)
    still(world, 0.5 + SLACK_S, 0.8)
    world.camera.on = True
    world.sleep_until(2)
    assert world.velocities(1.8, 2)[-1][1] > 0 and not world.done.is_set()


@case("V06")
def test_a_result_that_comes_late_is_as_old_as_its_picture(world, case):
    world.start()
    world.model.until = world.zero + 0.7
    world.camera.on = False  # nothing newer comes: only the old one is let go
    world.sleep_until(1.4)
    held = [x for x in world.model.log if x[1] - x[0] > 0.5]
    assert held or world.model.log[-1][1] <= world.zero + 0.1
    still(world, 0.5 + SLACK_S, 1.4)


@case("V07")
def test_of_twenty_pictures_that_waited_only_the_newest_is_looked_at(world, case):
    world.start()
    world.camera.on = False
    time.sleep(0.15)
    n = world.camera.n
    world.model.until = time.monotonic() + 1.0
    world.camera.push(Picture([person()], time.monotonic(), n + 1))
    time.sleep(0.05)
    for i in range(2, 22):
        world.camera.push(Picture([person(moved(A, 30 if i == 21 else 0))], time.monotonic(), n + i))
        time.sleep(0.02)
    time.sleep(1.0)
    assert [x[2] for x in world.model.log if x[2] > n] == [n + 1, n + 21]
    assert world.mind.one.thing.box == moved(A, 30)


@case("V08")
def test_explore_the_same_picture_sent_again_and_again(world, case):
    world.start()
    world.camera.again = Picture([person()], time.monotonic(), 1)
    world.sleep_until(3)
    v = world.velocities(0, 3)
    world.settings |= dict(went_on_for=round(shifts(v)[-1][0] - world.zero, 2) if shifts(v) else 0, picture_was_old=3.0)


@case("V09")
def test_without_pictures_the_time_ends_it(world, case):
    world.start(seconds=8)
    world.camera.on = False
    assert world.end(8) == "the time is up"
    assert 8 <= world.gave_up_at - world.steers_since < 8 + CYCLE_S + 0.1 + SLACK_S
    still(world, 0.5 + SLACK_S, world.gave_up_at - world.zero)


# Signs, and other people


@case("D07-up", "D07-wide")
def test_a_sign_ends_it_for_good(world, case):
    t0 = world.start()
    world.camera.things = [person(joints=UP if case.endswith("up") else wide(0))]
    world.sleep_until(0.6)
    assert world.end(0.1 + SLACK_S) == "the sign to stop"
    world.camera.things = [person(joints=body())]
    assert world.gave_up_at - t0 < 0.6 + SLACK_S
    world.stays_ended()


@case("X01")
def test_in_doubt_the_aircraft_itself_stops(world, case):
    world.start()
    world.camera.things = [person(moved(A, -20)), person(moved(A, 20))]
    world.sleep_until(1)
    assert world.mind.one.doubt
    still(world, 0.05 + CYCLE_S + SLACK_S, 1)
    assert world.truth[-1][3] == 0


@case("X07")
def test_somebody_elses_hand_is_no_sign(world, case):
    world.start()
    world.camera.things = [person(joints=body()), person(B_AWAY, joints=UP)]
    world.sleep_until(0.7)
    world.camera.things = [person(joints=body()), person(B_AWAY, joints=body())]
    world.sleep_until(1.5)
    assert not world.done.is_set() and not world.mind.stop
    assert world.velocities(1.2)[-1][1] > 0


@case("X08")
def test_when_the_one_is_gone_nobody_else_is_followed(world, case):
    world.start()
    world.camera.things = [person(B_AWAY)]
    assert world.end(2) == "the person is gone"
    still(world, 0.5 + SLACK_S, 1.4)
    world.stays_ended()


# Links


@case("L01")
def test_whether_it_flies_is_not_told_any_more(world, case):
    t0 = world.start()
    last = next(t for t, k, _ in reversed(world.relay.came) if k == "EXTENDED_SYS_STATE")
    world.relay.down = lambda name, q: name != "EXTENDED_SYS_STATE"
    assert "EXTENDED_SYS_STATE" in world.end(2)
    last = max(t for t, k, _ in world.relay.came if k == "EXTENDED_SYS_STATE")
    assert 1.0 < world.gave_up_at - last < 1.0 + CYCLE_S + 0.1 + SLACK_S
    world.stays_ended()


@case("L02")
def test_the_mode_is_not_told_any_more(world, case):
    world.start()
    world.relay.down = lambda name, q: name not in MODES
    assert "mode" in world.end(3)
    last = max(t for t, k, _ in world.relay.came if k in MODES)
    assert 1.7 < world.gave_up_at - last < 1.7 + CYCLE_S + 0.1 + SLACK_S
    world.stays_ended()


@case("L03")
def test_the_heartbeat_tells_the_mode_too(world, case):
    world.start()
    world.relay.down = lambda name, q: name != "CURRENT_MODE"
    world.sleep_until(4)
    assert not world.done.is_set() and world.velocities(3.8)[-1][1] > 0


@case("L04")
def test_the_tilt_of_the_camera_is_not_told_any_more(world, case):
    world.start()
    world.relay.down = lambda name, q: name != "GIMBAL_DEVICE_ATTITUDE_STATUS"
    world.sleep_until(2.2)
    world.relay.down = lambda name, q: True
    world.sleep_until(3)
    assert all(v[1] <= 0 for v in world.velocities(1.0 + CYCLE_S + SLACK_S, 2.2))
    assert world.velocities(2.8)[-1][1] > 0


@with_or_without
@case("L05")
def test_what_was_near_is_still_near_when_the_news_stop(world, case):
    world.start()
    world.relay.edit = tells(lambda: (around(front=80), 1200))
    world.sleep_until(0.5)
    world.relay.down = lambda name, q: name != "OBSTACLE_DISTANCE"
    world.sleep_until(1.5)
    no_shift(world, 0.1 + CYCLE_S + SLACK_S)


@with_lookout
@case("L06")
def test_only_seeing_that_it_is_gone_lets_it_go_on(world, case):
    world.start()
    world.relay.edit = tells(lambda: (around(front=80), 1200))
    world.sleep_until(0.6)
    world.relay.edit = tells(lambda: (around(elsewhere=0xFFFF), 1200))
    world.sleep_until(2)
    no_shift(world, 0.1 + CYCLE_S + SLACK_S)
    world.relay.edit = tells(lambda: (around(), 1200))
    world.sleep_until(3)
    assert world.velocities(2.8)[-1][1] > 0


@case("L07")
def test_a_sensor_that_sees_one_metre_is_not_enough(world, case):
    world.start()
    world.relay.edit = tells(lambda: ([101] * 72, 100))
    world.sleep_until(1.5)
    no_shift(world, 0.1 + CYCLE_S + SLACK_S)


@case("L08")
def test_news_from_behind_do_not_make_the_way_ahead_fresh(world, case):
    world.start()
    flips = iter(range(10 ** 6))
    world.relay.edit = tells(lambda: (around(front=300, behind=400 + 100 * (next(flips) % 2)), 1200))
    world.sleep_until(6)
    since = [v for v in world.velocities(0.1 + CYCLE_S)]
    went = sum(v[1] * (b[0] - v[0]) for v, b in zip(since, since[1:]))
    world.settings |= dict(went=round(went, 3))
    assert went <= 0.5 + 0.5 * (CYCLE_S + SLACK_S)
    still(world, 5, 6)


@case("L09")
def test_velocities_that_do_not_arrive_do_not_go_on(world, case):
    world.start()
    world.relay.up = lambda name, a: name != "set_position_target_local_ned_send"
    world.sleep_until(1)
    assert world.truth[-1][3] == 0 and all(v == 0 for t, *_, v, mode in world.truth if t > world.zero + 0.4 + 0.1 + SLACK_S)
    assert "took over" in world.end(4)
    assert world.truth[-1][4] == "GPS_ATTI"
    world.stays_ended()


@case("L10")
def test_nothing_goes_either_way_for_eight_seconds(world, case):
    world.start()
    world.relay.up = world.relay.down = lambda name, q: False
    world.sleep_until(8)
    world.relay.up = world.relay.down = lambda name, q: True
    assert "not known" in world.end(3)
    assert any("NOT given back" in x for x in world.said)
    world.stays_ended()
    assert world.truth[-1][3] == 0 and world.truth[-1][4] == "GPS_ATTI"


# Ways in and out


@pytest.mark.parametrize("world", [dict(up=0.0)], indirect=True, ids=["ground"])
@case("F01")
def test_on_the_ground_it_does_not_even_ask(world, case):
    world.start(follows=False)
    assert "not in the air" in world.end(2)
    world.stays_ended(2)
    assert not world.relay.commands() and world.truth[-1][4] == "GPS_ATTI"


@case("F02")
def test_refused_is_refused(world, case):
    really = world.aircraft.action

    def action(name, value=0.0):
        if name != "engage":
            return really(name, value)
        world.aircraft.seq += 1
        world.aircraft.answers[world.aircraft.seq] = "no"
        return world.aircraft.seq
    world.aircraft.action = action
    world.start(follows=False)
    assert "no control" in world.end(12)
    assert not goes(world.relay.velocities())
    world.stays_ended()


@case("F03")
def test_no_answer_and_no_mode_is_no(world, case):
    def old_mode(q):
        if q.get_type() in MODES:
            q.custom_mode = 106
    world.relay.edit, world.relay.down = old_mode, lambda name, q: name != "COMMAND_ACK"
    world.start(follows=False)
    assert "no control" in world.end(13)
    asked = world.relay.commands()[0][0]
    gave_up = world.relay.commands()[1][0]
    assert 4.9 < gave_up - asked < 5 + SLACK_S
    assert not goes(world.relay.velocities())
    assert "NOT given back" in world.why
    world.stays_ended()
    assert world.truth[-1][4] == "GPS_ATTI"


@case("F04")
def test_the_mode_is_answer_enough(world, case):
    def let_in(name, a):
        if name == "command_long_send" and a[2] == 92 and a[4] == 1:
            world.aircraft.action("engage")
        return True
    world.relay.up, world.relay.down = let_in, lambda name, q: name != "COMMAND_ACK"
    world.start()
    ours = next(t for t, k, q in world.relay.came if k in MODES and q.custom_mode == 117)
    assert not [v for v in goes(world.relay.velocities()) if v[0] < ours]
    assert len(world.relay.commands()) == 1


@case("F05")
def test_a_landing_is_the_pilots(world, case):
    world.start()
    world.aircraft.action("land")
    assert world.end(1) in ("it is not in the air any more", "the remote controller or the aircraft took over")
    time.sleep(1)
    assert world.aircraft.mode == "AUTO_LANDING" or not world.aircraft.motors
    world.stays_ended()
    assert not world.aircraft.motors


@case("F06")
def test_giving_back_without_an_answer_is_said(world, case):
    world.start()
    world.relay.down = lambda name, q: name != "COMMAND_ACK"
    world.camera.things = [person(joints=UP)]
    assert world.end(7) == "the sign to stop"
    assert any("NOT given back" in x for x in world.said)
    world.stays_ended()


@case("F07")
def test_the_model_breaks_and_the_pictures_stop(world, case):
    world.start()
    world.model.broken = True
    time.sleep(0.06)
    world.camera.on = False
    assert "cannot see" in world.end(1)
    world.stays_ended()
    assert world.truth[-1][4] == "GPS_ATTI" and not world.said[1:]


@case("F08-sign", "F08-pilot")
def test_the_sign_and_the_pilot_at_once(world, case):
    world.start()
    both = [lambda: setattr(world.mind, "stop", True), lambda: world.aircraft.action("release")]
    for do in both if case.endswith("sign") else both[::-1]:
        do()
    assert world.end(1) in ("the sign to stop", "the remote controller or the aircraft took over")
    world.stays_ended()
    assert world.truth[-1][4] == "GPS_ATTI"


@case("F09")
def test_the_program_dies(world, case):
    world.start()
    world.relay.up = lambda name, a: False  # not a word more
    world.sleep_until(6)
    late = [x for x in world.truth if x[0] > world.zero + 0.4 + 0.1 + SLACK_S]
    assert all(v == 0 for *_, v, mode in late)
    assert late[0][4] == "JOYSTICK" and all(mode == "GPS_ATTI" for t, *_, mode in late if t > world.zero + 3 + SLACK_S)


@with_lookout
@case("F10")
def test_the_picture_comes_back_and_the_distances_do_not(world, case):
    world.start()
    world.relay.edit = tells(lambda: (around(front=80), 1200))
    world.sleep_until(0.6)
    world.camera.on = False
    world.relay.down = lambda name, q: name != "OBSTACLE_DISTANCE"
    world.sleep_until(1.4)
    world.camera.on = True
    world.sleep_until(3)
    assert not world.done.is_set() and world.mind.sighting
    assert all(v[1] <= 0 for v in world.velocities(0.1 + CYCLE_S + SLACK_S))


@case("F11")
def test_the_pilot_takes_over_while_it_sees_nothing(world, case):
    world.start()
    world.camera.on = False
    world.sleep_until(0.8)
    world.aircraft.action("release")
    time.sleep(0.05)
    world.camera.on = True
    assert "took over" in world.end(1)
    world.stays_ended()


@case("F12")
def test_a_result_after_the_time_is_up(world, case):
    world.start(seconds=5)
    began = world.steers_since
    time.sleep(max(0, began + 4.9 - time.monotonic()))
    world.model.until = time.monotonic() + 2
    world.end(3)
    assert world.why == "the time is up"
    back = next(t for t, c, p in world.relay.commands(began + 4) if p[0] == 0)
    assert 5 <= back - began < 5 + CYCLE_S + SLACK_S
    world.stays_ended()
    assert world.model.log[-1][1] > world.zero


