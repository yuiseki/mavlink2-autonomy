from mavlink2_autonomy.follow import STILL, Follow


def go(sighting, **k):
    f = Follow(**k)
    f.see(sighting, 0)
    return f.velocity(0.1)


def test_turns_towards_the_person():
    assert go((0.2, 0, 0.1))[3] > 0 > go((-0.2, 0, 0.1))[3]
    assert go((0.5, 0, 0.1))[3] <= 25


def test_comes_nearer_goes_back_and_not_too_fast():
    assert go((0, 0, 0.1), size=0.2)[0] == 0.5
    assert go((0, 0, 0.4), size=0.2)[0] == -0.5
    assert go((0, 0, 0.2), size=0.2)[0] == 0


def test_does_not_move_without_a_distance_or_sideways_on():
    assert go((0, 0, None), size=0.2) == STILL
    assert go((0.3, 0, 0.1), size=0.2)[0] == 0


def test_stops_when_nothing_was_seen_for_a_while():
    f = Follow(size=0.2)
    assert f.velocity(0) == STILL
    f.see((0.2, 0, 0.1), 0)
    f.see(None, 0.4)
    assert f.velocity(0.4) != STILL
    assert f.velocity(0.6) == STILL
