import numpy as np

from mavlink2_autonomy.gesture import Raised, hand_up


def body(left=(130, 200), left_elbow=(130, 160), sure=1.0):
    """Someone 200 pixels high who stands, arms down unless told otherwise. y goes down."""
    j = np.full((17, 3), sure, float)
    j[:5, :2] = [(100, 60), (105, 55), (95, 55), (110, 58), (90, 58)]
    j[[5, 6], :2], j[[11, 12], :2] = [(120, 90), (80, 90)], [(115, 160), (85, 160)]
    j[[7, 8], :2], j[[9, 10], :2] = [left_elbow, (70, 125)], [left, (70, 160)]
    j[13:, :2] = [(115, 200), (85, 200), (115, 240), (85, 240)]
    return j


UP = body((130, 15), (130, 50))


def test_a_hand_up_high():
    assert hand_up(UP)


def test_what_people_do_with_their_hands_is_not_a_sign():
    assert not hand_up(None)
    assert not hand_up(body())
    assert not hand_up(body((105, 100), (130, 130)))  # a remote controller before the chest
    assert not hand_up(body((108, 58), (135, 85)))  # a phone at the ear, a hand over the eyes
    assert not hand_up(body((105, 45), (135, 70)))  # holding a hat


def test_joints_that_are_guesses_do_not_count():
    j = UP.copy()
    j[9, 2] = 0.3
    assert not hand_up(j)


def test_it_has_to_be_held():
    r = Raised(hold_s=0.5, times=4)
    assert [r.see(UP, t / 10) for t in range(7)] == [False] * 5 + [True] * 2


def test_one_picture_may_miss_it_but_not_two():
    r = Raised(hold_s=0.5, times=4)
    for t in range(3):
        r.see(UP, t / 10)
    r.see(None, 0.3)
    r.see(UP, 0.4)
    assert r.see(UP, 0.5)
    r.see(None, 0.6)
    r.see(None, 0.7)
    assert not r.see(UP, 0.8)


def test_few_pictures_are_not_enough_however_long():
    r = Raised(hold_s=0.5, times=4)
    r.see(UP, 0)
    assert not r.see(UP, 1)
