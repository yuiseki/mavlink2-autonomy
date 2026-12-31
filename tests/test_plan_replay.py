"""V, D and X of docs/SIMULATION_PLAN.ja.md that need no aircraft: made-up pictures and a clock of our own. They say nothing about how good a model is."""
import pytest

from mavlink2_autonomy.follow import STILL
from mavlink2_autonomy.pilot import Mind
from test_gesture import UP, body, wide
from world import A, Model, Picture, case, moved, person, record

HZ = 20
B_THERE = (100, 200, 200, 400)


class Film:
    """t = 0 is the last picture of two seconds in which A was followed."""

    def __init__(self, size=0.4, begin=True):
        self.mind, self.n, self.log = Mind(Model(), size), 0, []
        if begin:
            for n in range(-2 * HZ, 1):
                self.show(n / HZ, person())
            assert self.mind.velocity(0.0)[0] > 0 or size != 0.4

    def show(self, t, *things):
        self.n += 1
        self.mind.see(Picture(things, t, self.n), t)
        v = self.mind.velocity(t)
        self.log.append((t, self.box, v, self.mind.one.why))
        return v

    @property
    def box(self):
        thing = self.mind.one.thing
        return thing and thing.box

    def at(self, t):
        return self.mind.velocity(t)

    def note(self, case, **more):
        record(case, vehicle=None, seen=[(round(t, 3), b, [round(float(x), 3) for x in v], why) for t, b, v, why in self.log], why=self.mind.one.why, **more)


@pytest.fixture
def film():
    return Film()


@pytest.fixture
def fresh():
    return Film(begin=False)


@case("V01")
def test_one_picture_that_is_missing_changes_nothing(film, case):
    assert film.show(0.1, person())[0] > 0
    assert film.box == A and not film.mind.one.gone


@case("V02")
def test_half_a_second_without_a_picture_and_no_more(film, case):
    assert film.at(0.499)[0] > 0 and film.at(0.5)[0] > 0
    assert film.at(0.501) == STILL


@case("V05")
def test_a_second_and_a_half_with_nobody_there_and_it_is_over(film, case):
    for n in range(1, 30):
        film.show(n / HZ)
    film.show(1.499)
    film.show(1.5)
    assert not film.mind.one.gone
    film.show(1.501)
    assert film.mind.one.gone
    for n in range(20):
        assert film.show(1.6 + n / HZ, person()) == STILL
    assert film.mind.one.gone


@case("D01")
def test_four_pictures_of_somebody_who_is_not_there(fresh, case):
    for round_ in range(3):
        for n in range(4):
            assert fresh.show(round_ + n / HZ, person()) == STILL
        assert fresh.show(round_ + 0.2) == STILL
        assert fresh.mind.one.times == 0


@case("D02")
def test_explore_somebody_who_is_not_there_for_longer(fresh, case):
    went = [n + 1 for n in range(20) if fresh.show(n / HZ, person()) != STILL]
    fresh.note(case, first_picture_with_a_velocity=went[0] if went else None)


@case("D03")
def test_who_is_hardly_seen_is_not_begun_with(fresh, case):
    assert all(fresh.show(n / HZ, person(score=0.49)) == STILL for n in range(10))
    assert fresh.box is None


@case("D04-0.14", "D04-0.15")
def test_who_is_hardly_seen_is_gone_on_with_from_015(film, case):
    score = float(case[4:])
    film.show(0.05, person(score=score))
    assert (film.box is not None) == (score == 0.15)
    assert (film.at(0.52)[0] > 0) == (score == 0.15)


@case("D05")
def test_something_else_in_the_same_place_is_not_the_person(film, case):
    for n in range(1, 41):
        v = film.show(n / HZ, person(kind="dog"))
        assert film.box is None
        assert n / HZ <= 0.5 or v == STILL
    assert film.mind.one.gone


@case("D06-bottom", "D06-top")
def test_cut_off_by_the_edge_there_is_no_size_from_the_first_picture_on(case):
    inside, cut = ((450, 350, 550, 550), (450, 350, 550, 600)) if case.endswith("bottom") else ((450, 50, 550, 250), (450, 0, 550, 250))
    film = Film(begin=False)
    for n in range(20):
        v = film.show(n / HZ, person(inside))
    assert v[0] > 0
    for n in range(20, 30):
        v = film.show(n / HZ, person(cut))
        assert film.mind.sighting[2] is None and v[:3] == (0, 0, 0)


@case("D08")
def test_two_halves_of_a_sign_are_not_one(film, case):
    t = 0
    for joints, n in (UP, 7), (body(), 2), (UP, 7):
        for _ in range(n):
            t += 1 / HZ
            film.show(t, person(joints=joints))
            assert not film.mind.stop


@case("D09")
def test_the_fourth_picture_of_the_sign_stops_it_with_one_missing(film, case):
    for t, joints in (1.0, UP), (1.2, UP), (1.3, None), (1.4, UP):
        film.show(t, person(joints=joints))
        assert not film.mind.stop
    assert film.show(1.5, person(joints=UP)) == STILL
    film.show(1.6, person(joints=body()))
    assert film.mind.stop and film.at(1.6) == STILL


@case("D10")
def test_explore_somebody_who_crouches(case):
    film, went, x = Film(size=0.2), 0.0, 6.24  # m away: 1.7 m high look 0.2 from there
    for n in range(1, 401):
        high = 200 * 6.24 / x * (0.5 if n > 20 else 1)
        v = film.show(n / HZ, person((450, 300 - high / 2, 550, 300 + high / 2)))
        x, went = x - v[0] / HZ, went + v[0] / HZ
    film.note(case, went=went, distance_before=6.24, distance_after=x)


def fork(flip, swap):
    a, b = moved(A, -20), moved(A, 20)
    if flip:
        a, b = b, a
    things = [person(a), person(b)]
    return things[::-1] if swap else things


FORKS = [(flip, swap) for flip in (False, True) for swap in (False, True)]


@pytest.mark.parametrize("flip, swap", FORKS)
@case("X01")
def test_two_who_could_be_the_one_take_the_way_out_at_once(film, case, flip, swap):
    assert film.show(0.05, *fork(flip, swap)) == STILL
    assert film.mind.one.doubt


@pytest.mark.parametrize("flip, swap", FORKS)
@case("X02")
def test_in_doubt_for_long_it_is_over_and_nobody_is_taken_instead(film, case, flip, swap):
    for n in range(1, 33):
        assert film.show(n / HZ, *fork(flip, swap)) == STILL
    assert film.mind.one.gone
    for n in range(33, 60):
        assert film.show(n / HZ, person(moved(A, 20))) == STILL


@pytest.mark.parametrize("flip, swap", FORKS)
@case("X03")
def test_when_the_doubt_is_over_it_goes_on(film, case, flip, swap):
    for n in range(1, 5):
        assert film.show(n / HZ, *fork(flip, swap)) == STILL
    assert film.show(5 / HZ, person())[0] > 0
    assert film.box == A


@case("X04")
def test_a_bigger_one_nearer_to_the_middle_changes_nothing(film, case):
    big = 200, 50, 500, 580
    for n in range(1, 21):
        film.show(n / HZ, person(big, 0.95), person(moved(A, 5 * n)))
        assert film.box == moved(A, 5 * n)


def pass_by(turn_back):
    """They come from both sides, 5 px a picture, and are one on top of the other at n = 0."""
    film, boxes = Film(begin=False), []
    for n in range(-60, 61):
        way = -abs(n) if turn_back else n
        a, b = moved(A, 5 * way), moved(A, -5 * way)
        if n < -40:
            film.show(n / HZ, person(a))
        else:
            film.show(n / HZ, person(a), person(b))
        boxes.append((n, film.box, a, b))
    return film, boxes


@case("X05", "X06")
def test_explore_two_who_pass_each_other_or_turn_back(case):
    film, boxes = pass_by(turn_back=case == "X06")
    other, _ = pass_by(turn_back=case != "X06")
    wrong = [n for n, box, a, b in boxes if box == b != a]
    film.note(case, wrong_pictures=len(wrong), first_wrong=wrong[0] if wrong else None,
              doubt=[n for n, box, a, b in boxes if box is None and n >= -40], ends_with=("A" if boxes[-1][1] == boxes[-1][2] else "B" if boxes[-1][1] else None),
              same_as_the_other=[x[1] for x in film.log] == [x[1] for x in other.log])
