import numpy as np
import pytest

from mavlink2_autonomy.detect import Thing
from mavlink2_autonomy.one import One

IMG = np.zeros((270, 480, 3), np.uint8)


class Fake:
    things = []

    def find(self, img):
        return self.things


def person(x, height=100, y=135, score=0.9):
    return Thing("person", score, (x - 20, y - height / 2, x + 20, y + height / 2))


class Eye:
    def __init__(self, **k):
        self.fake = Fake()
        self.one = One(self.fake, **{"sure": 1, **k})

    def see(self, at, *things):
        self.fake.things = list(things)
        return self.one.find(IMG, at)


@pytest.fixture
def eye():
    return Eye()


def test_takes_the_middle_one_and_stays_with_it(eye):
    assert eye.see(0, person(60), person(250))[0] == pytest.approx(10 / 480)
    assert eye.see(0.05, person(60), person(255))[0] == pytest.approx(14 / 480, abs=0.01)
    assert eye.one.thing.box[0] == 235


def test_is_never_handed_to_another(eye):
    eye.see(0, person(250))
    assert eye.see(0.1, person(60)) is None
    assert eye.one.thing is None  # nobody else's hand counts
    assert eye.see(0.2, person(255))


def test_in_doubt_it_says_nothing(eye):
    eye.see(0, person(240))
    assert eye.see(0.1, person(228), person(252)) is None
    assert "two" in eye.one.why


def test_one_sighting_is_not_enough_to_start():
    eye = Eye(sure=3)
    assert eye.see(0, person(240)) is None
    assert eye.see(0.1) is None
    assert eye.see(0.2, person(240)) is None
    assert eye.see(0.3, person(241)) is None
    assert eye.see(0.4, person(242))


def test_gone_too_long_is_gone(eye):
    eye.see(0, person(240))
    assert eye.see(2, person(240)) is None
    assert eye.see(2.1, person(240)) is None


def test_cut_off_it_is_still_the_same_one_but_has_no_size(eye):
    """At the edge the box trembles by a few pixels: that must not make it come and go."""
    for n in range(40):
        x, _, size = eye.see(n / 20, Thing("person", 0.9, (220, n % 3, 260, 200)))
        assert x == pytest.approx(0, abs=0.01) and size is None


def test_a_faint_one_is_enough_to_go_on_but_not_to_begin(eye):
    faint = Thing("person", 0.2, (220, 80, 260, 180))
    assert eye.see(0, faint) is None
    eye.see(0.1, person(240, 100, 130))
    assert eye.see(0.2, faint)


def test_other_things_do_not_count(eye):
    assert eye.see(0, Thing("car", 0.9, (200, 100, 260, 160))) is None


def test_cut_off_is_what_the_model_saw_not_what_was_smoothed(eye):
    """A reviewer found it: the smoothed box was still inside the picture, and half a person looked like one far away."""
    eye.see(0, person(240, y=200))
    assert eye.see(0.07, person(240, y=205))[2]
    x, _, size = eye.see(0.14, person(240, height=80, y=230))  # its feet are at the edge
    assert eye.one.box[3] * 480 < 266 and size is None
