"""#7610, п. 3: «иди за мной» - робот помнит, во что человек одет, и не путает его с другими.

Контракт (``core.person_look``, ``core.follow_who``; два кадра в секунду, точки - в карте, робот - в её начале):
  1. Похожесть - по самым похожим из запомненных взглядов: спереди и со спины он разный, а смазанный кадр ничего не
     решает. Помнится мало - судить рано.
  2. Одет иначе - не он, хоть и стоит на его дороге один. Один странный кадр его самого не отнимает.
  3. Пропал, а нашёлся один одетый так же - он, хоть и в стороне от дороги; но не там, куда он не успел бы дойти. Двое
     одеты так же - судит дорога.
  4. Мелькнул вдали одетый так же - робот едет рассмотреть.
  5. Робот не запоминает чужую одежду. Зрение о ней молчит - всё как без неё (``test_issue_7023_follow_who.py``).
Настоящие сцены с толпой - ``tests/unit/sim/test_sim_follow_crowd.py``.
"""

import math
from dataclasses import replace

import pytest

from rob_box_mcp_tools.core import follow_who as who
from rob_box_mcp_tools.core.person_look import ALIKE, BETWEEN_S, CLOSEST, FIRST, KNOWN, LAST, UNLIKE, Clothes, Look

pytestmark = pytest.mark.unit

EYE = (0.0, 0.0)


def _look(like, turn=0.0):
    """Взгляд, похожий на его одежду (``HIS``) на ``like``; ``turn`` - чем отличаются одинаково похожие."""
    rest = math.sqrt(1.0 - like * like)
    return Look((like, rest * math.cos(turn), rest * math.sin(turn)))


HIS, UNCLEAR, OTHERS, NOTHING = _look(1.0), _look(0.6), _look(0.2), _look(-0.1)
#: Он уходит от робота прямо, метр в секунду.
WALK = [(2.0 + 0.5 * step, 0.0) for step in range(12)]
LAST_SEEN = WALK[-1]


def _seen(track, stamp, *people, around=who.Around()):
    """Кадр: люди - точка и вид. -> трек, нашёлся ли он."""
    frame = [who.Candidate(point, stamp, look=look) for point, look in people]
    return who.recognise(track, frame, EYE, around, stamp)


def _walked(points=tuple(WALK), look=HIS):
    """Трек человека, которого видели в этих точках раз в полсекунды."""
    track = who.Track(points[0], 0.0, 0.0)
    for index, point in enumerate(points):
        track, found = _seen(track, index / 2.0, (point, look))
        assert found
    return track


def _watch(track, *people, pause=4.0, frames=8):
    """Одни и те же люди ``frames`` кадров подряд. -> трек, на каком кадре (с 1) нашёлся он."""
    first = track.stamp + pause
    for number in range(1, frames + 1):
        track, found = _seen(track, first + (number - 1) / 2.0, *people)
        if found:
            return track, number
    return track, None


# ---------------------------------------------------------------- вид


def _worn(*looks):
    clothes = Clothes()
    for number, look in enumerate(looks):
        clothes = clothes.seen(look, float(number))
    return clothes


def test_a_look_is_a_direction_and_not_a_length():
    assert Look((3.0, 4.0)).numbers == pytest.approx((0.6, 0.8))
    assert Look((3.0, 4.0)).like(Look((30.0, 40.0))) == pytest.approx(1.0)
    assert Look((1.0, 0.0)).like(Look((0.0, 2.0))) == pytest.approx(0.0)
    assert Look((0.0, 0.0)).like(HIS) == 0.0, "сеть промолчала - ни на кого не похож, а не деление на ноль"


def test_clothes_are_judged_after_several_looks():
    assert _worn(*[HIS] * (CLOSEST - 1)).like(HIS) is None
    assert _worn(*[HIS] * CLOSEST).like(HIS) == pytest.approx(1.0)
    assert _worn(*[HIS] * CLOSEST).like(None) is None
    assert [_worn(*[HIS] * count).known for count in (KNOWN - 1, KNOWN)] == [False, True]


def test_front_and_back_are_both_his_and_a_smeared_look_decides_nothing():
    front, back = HIS, _look(0.3)
    clothes = _worn(front, front, back, back, back, NOTHING)
    assert clothes.like(front) > ALIKE and clothes.like(back) > ALIKE
    assert _worn(HIS, NOTHING, HIS).like(HIS) == pytest.approx(1.0), "половина взглядов - лучшие, остальные не в счёт"


def test_the_first_looks_stay_and_the_later_ones_change():
    looks = [_look(0.5, turn / 10.0) for turn in range(FIRST + LAST + 5)]
    clothes = _worn(*looks)
    assert clothes.first == tuple(looks[:FIRST]) and clothes.last == tuple(looks[-LAST:])


def test_neighbour_frames_are_one_look():
    clothes = _worn(HIS)
    assert clothes.seen(OTHERS, BETWEEN_S / 2.0) is clothes
    assert clothes.seen(None, 9.0) is clothes
    assert len(clothes.seen(HIS, BETWEEN_S).first) == 2


# ---------------------------------------------------------------- одет иначе


def test_who_is_dressed_otherwise_is_not_him_even_alone_on_his_road():
    ahead = (LAST_SEEN[0] + 1.0, 0.0)
    assert _watch(_walked(), (ahead, OTHERS))[1] is None
    looked_around = replace(_walked(), looks=())
    assert _watch(looked_around, (ahead, OTHERS), frames=30)[1] is None, "и когда больше смотреть не на кого"
    assert _watch(_walked(), (ahead, None))[1] is not None, "вида нет - судит дорога"
    assert _watch(_walked(), (ahead, UNCLEAR))[1] is not None, "вид ничего не говорит - судит дорога"


def test_in_the_frame_his_is_the_one_dressed_as_he_is():
    """Чужой вошёл между роботом и дорогой: к ней он ближе, а одет иначе."""
    his, nearer = (LAST_SEEN[0] + 0.5, 0.45), (LAST_SEEN[0] + 0.5, 0.0)
    track, found = _seen(_walked(), _walked().stamp + 0.5, (nearer, OTHERS), (his, HIS))
    assert found and track.point == his
    assert [(other.last.point, other.stranger) for other in track.others] == [(nearer, True)]


def test_one_odd_look_does_not_take_him_away():
    """Нагнулся, вышел на солнце: в следующем же кадре там, где его ждали, один человек - это он."""
    track, next_place = _walked(), (LAST_SEEN[0] + 0.5, 0.0)
    found, number = _watch(track, (next_place, NOTHING), pause=0.5)
    assert number == 1 and found.point == next_place
    assert found.clothes == track.clothes, "а странный взгляд робот не запомнил"
    beside = (LAST_SEEN[0] + 0.5, 1.5)
    assert _watch(track, (next_place, NOTHING), (beside, None), pause=0.5, frames=1)[1] is None, "их двое"


# ---------------------------------------------------------------- одет так же


def test_the_only_one_dressed_as_he_is_is_him_wherever_he_stands():
    aside, stranger = (LAST_SEEN[0], 3.0), (LAST_SEEN[0] + 1.0, 0.0)
    track, number = _watch(_walked(), (aside, HIS), (stranger, OTHERS))
    assert number == 2 and track.point == aside
    track, _number = _watch(_walked(), (aside, None), (stranger, None))
    assert track.point == stranger, "без одежды робот поехал бы за тем, кто на дороге"


def test_he_could_not_have_got_there_so_it_is_the_same_jacket():
    far = (LAST_SEEN[0], 6.0)
    assert _watch(_walked(), (far, HIS), pause=0.5, frames=4)[1] is None
    assert _watch(_walked(), (far, HIS), pause=4.0)[1] == 2


def test_of_two_dressed_alike_the_road_decides():
    on_road, aside = (LAST_SEEN[0] + 1.0, 0.0), (LAST_SEEN[0], 3.0)
    track, _number = _watch(_walked(), (aside, HIS), (on_road, HIS))
    assert track.point == on_road
    both_aside = _watch(_walked(), (aside, HIS), ((LAST_SEEN[0], -3.0), HIS))
    assert both_aside[1] is None, "и дорога не сказала - робот не гадает"


def test_who_was_beside_him_is_not_him_in_any_jacket():
    beside = (LAST_SEEN[0], 1.5)
    track, _found = _seen(_walked(), _walked().stamp + 0.5, ((LAST_SEEN[0] + 0.5, 0.0), HIS), (beside, HIS))
    assert _watch(track, (beside, HIS), frames=30)[1] is None


def test_the_robot_goes_to_look_at_a_far_glimpse_of_his_jacket():
    """Осматривался у двери: вдалеке раз мелькнули двое - в его куртке и в чужой, к дороге ближе."""
    his, other = (LAST_SEEN[0] - 0.5, 5.0), (LAST_SEEN[0], 2.0)
    track, _number = _watch(_walked(), (his, HIS), (other, OTHERS), frames=1)
    assert who.glimpsed(track) == his
    track, _number = _watch(_walked(), (his, None), (other, None), frames=1)
    assert who.glimpsed(track) == other
    track, _number = _watch(_walked(), (his, None), frames=1)
    assert who.glimpsed(track) is None, "так далеко от дороги - только за его курткой"


# ---------------------------------------------------------------- что робот запоминает


def test_after_a_gap_the_robot_learns_only_the_same_clothes():
    """Он пропал на две секунды, на его дороге - кто-то. Он ли это, видно не сразу: чужую одежду робот не учит."""
    track, ahead = _walked(), (LAST_SEEN[0] + 1.5, 0.0)
    found, number = _watch(track, (ahead, UNCLEAR), pause=2.0)
    assert number == 1 and found.clothes == track.clothes
    found, number = _watch(track, (ahead, HIS), pause=2.0)
    assert number == 1 and found.clothes != track.clothes


def test_a_frame_older_than_the_track_still_tells_how_he_is_dressed():
    """Кадры, пришедшие, пока робот его искал, места не говорят, а запомнить по ним человека можно."""
    track = who.Track((2.0, 0.0), 10.0, seen_at=100.0)
    for stamp in (7.0, 8.0, 9.0):
        track = who.advance(track, who.Candidate((1.5, 0.3), stamp, look=HIS), seen_at=101.0)
    assert (track.point, track.stamp) == ((2.0, 0.0), 10.0) and track.clothes.like(HIS) == pytest.approx(1.0)


def test_he_turned_around_and_the_robot_learned_his_other_side():
    """Со спины похож не меньше чем на половину - он тот же; через несколько кадров робот знает и его спину."""
    back = _look(UNLIKE + 0.05)
    track = _walked()
    for step in range(1, 9):
        track, found = _seen(track, track.stamp + 0.5, ((LAST_SEEN[0], 0.1 * step), back))
        assert found
    assert track.clothes.like(back) > ALIKE and track.clothes.like(HIS) > ALIKE
