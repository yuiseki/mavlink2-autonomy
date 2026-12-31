import math

import pytest

from mavlink2_autonomy.follow import HFOV_DEG, STILL, Follow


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


def size_of(x, h, tall=1.7):
    """How high a person looks, in parts of the width, `x` m away along the ground and with the aircraft `h` m up; and where, and the tilt."""
    feet, head = math.atan2(h, x), math.atan2(h - tall, x)
    middle = (feet + head) / 2
    return (math.tan(feet - middle) + math.tan(middle - head)) / (2 * math.tan(math.radians(HFOV_DEG / 2))), -math.degrees(middle)


@pytest.mark.parametrize("h", [3, 5, 8])
def test_from_above_it_never_flies_over_the_person(h):
    """Seen steeply from above a person looks smaller the nearer they are, and "too small" would mean "go nearer" until above them."""
    assert size_of(h / 4, h)[0] < size_of(h, h)[0] > size_of(4 * h, h)[0]
    for start in (0.3 * h, 0.8 * h, 4 * h):
        f, x = Follow(size=0.3), start
        for n in range(1200):
            size, f.tilt = size_of(x, h)
            f.see((0, 0, size), n / 15)
            x -= f.velocity(n / 15)[0] / 15
        assert x >= min(start, 0.9 * h) - 0.01


def test_where_in_the_picture_the_person_is_counts_for_the_angle():
    f = Follow(size=0.3)
    f.tilt = -30
    f.see((0, 0, 0.1), 0)
    assert f.velocity(0)[0] > 0
    f.see((0, 0.2, 0.1), 0)  # lower in the picture: 45 degrees down
    assert f.velocity(0)[0] == 0
    f.see((0, 0.2, 0.9), 0)
    assert f.velocity(0)[0] < 0  # going away is never wrong
    f.tilt = None
    f.see((0, 0, 0.1), 0)
    assert f.velocity(0)[0] == 0
