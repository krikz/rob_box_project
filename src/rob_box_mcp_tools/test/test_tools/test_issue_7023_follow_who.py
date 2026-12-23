"""#7023: «за мной» среди других людей - робот помнит остальных и не едет за чужим.

Контракт (``core.follow_who``; два кадра в секунду, как на стенде, точки - в карте, робот - в её начале):
  1. В кадре двое - он тот, кто на его дороге. Второй с этой минуты посторонний: за ним робот не поедет, даже когда
     человек пропал, а робот осмотрелся.
  2. Человек ненадолго пропал и снова на своей дороге - он сразу. Пропал надолго - за тем, кто там появился, робот
     сначала следит: ``WATCH_TIMES`` раз за ``WATCH_S``. Кто-то стоит на его дороге - сначала рассмотреть и остальных.
  3. Незнакомец в стороне от дороги: идёт - он, только если робот уже доехал туда, где его видел; стоит - только если
     робот там осмотрелся или больше смотреть не на кого. Двое на равных - робот не гадает.
  4. Не он: кто увиден там, куда он не успел бы дойти; кто шёл к его дороге со стороны; кто угодно, пока лидар видит
     человека на прежнем месте.
  5. Лицо и тело в одном месте - один человек. Увиденный дважды по пути - тоже один. Мелькнул, там уже пусто, а дальше
     стоит один - это он.
  6. Ход - по прямому куску из нескольких наблюдений: точка дальнего дрожит, и стоящий вдали не «идёт».
Цели по этому треку - в ``test_issue_7023_follow_corner.py``.
"""

import math
from dataclasses import replace

import pytest

from rob_box_mcp_tools.core import approach as ap
from rob_box_mcp_tools.core import follow as fl
from rob_box_mcp_tools.core import follow_who as who

pytestmark = pytest.mark.unit

EYE = (0.0, 0.0)
#: Лидар на прежнем месте: его там уже нет или он ещё там.
GONE, STAYS = who.Around(), who.Around(gone=False)
#: Он уходит от робота прямо, метр в секунду.
WALK = ((2.0, 0.0), (2.5, 0.0), (3.0, 0.0), (3.5, 0.0))
#: Он стоит в трёх метрах.
STAND = ((3.0, 0.0),) * 4


def _walked(*points):
    """Трек человека, которого видели в этих точках раз в полсекунды."""
    track = who.Track(points[0], 0.0, 0.0)
    for index, point in enumerate(points):
        track, found = who.recognise(track, [who.Candidate(point, index / 2.0)], EYE, STAYS, index / 2.0)
        assert found
    return track


def _watch(track, *frames, pause=0.5, around=GONE, robot=EYE):
    """Кадры раз в полсекунды, первый - через ``pause`` после его последнего. -> трек, на каком (с 1) нашёлся он."""
    first = track.stamp + pause
    for number, points in enumerate(frames, 1):
        stamp = first + (number - 1) / 2.0
        track, found = who.recognise(track, [who.Candidate(point, stamp) for point in points], robot, around, stamp)
        if found:
            return track, number
    return track, None


def _looked_around(track):
    """Робот доехал туда, где его видели, осмотрелся и никого не нашёл."""
    return replace(track, looks=())


def _left(track):
    """Там, где робот видел остальных, лидар уже никого не находит."""
    return replace(track, others=tuple(replace(other, left=True) for other in track.others))


# ---------------------------------------------------------------- он виден


def test_of_two_in_the_frame_he_is_the_one_on_his_road():
    track, number = _watch(_walked(*WALK), [(3.6, 1.2), (4.0, 0.1)])
    assert number == 1 and track.point == (4.0, 0.1)
    assert [(other.first.point, other.stranger) for other in track.others] == [((3.6, 1.2), True)]


def test_two_walk_towards_each_other_and_the_track_stays_with_him():
    track = _walked(*WALK)
    for step in range(8):
        his, theirs = (4.0 + 0.5 * step, 0.0), (7.0 - 0.5 * step, 0.7)
        track, number = _watch(track, [theirs, his])
        assert (number, track.point) == (1, his)


def test_a_face_and_a_body_in_one_place_are_one_person():
    body, face = who.Candidate((4.0, 0.0), 2.0), who.Candidate((4.1, 0.3), 2.0, "anna")
    track, found = who.recognise(_walked(*WALK), [face, body], EYE, GONE, 2.0)
    assert found and (track.point, track.candidate_id, track.others) == (body.point, "anna", ())


def test_the_same_face_wins_over_a_nearer_stranger():
    track = replace(_walked(*[(2.0, 0.0)] * 3), candidate_id="abcd1234ffff")
    stranger, face = who.Candidate((2.1, 0.0), 1.5), who.Candidate((3.2, 0.0), 1.5, "abcd1234")
    track, found = who.recognise(track, [stranger, face], EYE, STAYS, 1.5)
    assert found and track.point == face.point and track.others[0].stranger


def test_between_two_frames_he_may_turn_and_after_a_gap_it_may_be_somebody_else():
    assert _watch(_walked(*WALK), [(3.9, 0.7)])[1] == 1
    assert _watch(_walked(*WALK), [(4.9, 0.7)], pause=1.5)[1] is None


# ---------------------------------------------------------------- его не видно, а кто-то есть


def test_who_was_seen_beside_him_is_never_him():
    """Стенд 23.12.2026: за дверью комнаты стояли трое, человек скрылся - и робот доехал до чужого."""
    standing = (5.0, 1.0)
    track, _number = _watch(_walked(*WALK), [(4.0, 0.0), standing])
    assert _watch(_looked_around(track), *[[standing]] * 8, pause=3.0)[1] is None
    unseen = _looked_around(replace(track, others=()))
    assert _watch(unseen, *[[standing]] * 8, pause=3.0)[1] == who.WATCH_TIMES, "его рядом с ним не видели - это он"


def test_back_on_his_road_he_is_known_at_once_but_not_after_a_long_time():
    assert _watch(_walked(*WALK), [(5.5, 0.0)], pause=2.0)[1] == 1
    later = [[(4.0 + 0.5 * step, 0.0)] for step in range(8)]
    track, number = _watch(_walked(*WALK), *later, pause=6.0)
    assert number == who.WATCH_TIMES and track.point == (5.0, 0.0)
    assert track.velocity == pytest.approx((1.0, 0.0)), "пока следили, увидели и ход"


def test_he_stood_and_went_on_away_from_the_robot():
    """Постоял в двери и вошёл: дальше его дорога - от робота через то место, где он стоял."""
    assert _watch(_walked(*STAND), *[[(5.5, 0.3)]] * 8, pause=5.0)[1] == who.WATCH_TIMES
    assert _watch(_walked(*STAND), *[[(3.0, 2.5)]] * 8, pause=5.0)[1] is None


def test_who_stands_on_his_road_waits_until_the_others_are_watched():
    """За дверью стоят несколько человек: первым робот увидел не обязательно того, кто ближе всех к дороге."""
    there, other = (4.5, 0.4), (5.0, 3.0)
    track = _walked(*WALK)
    assert _watch(track, *[[there]] * 8, pause=6.0)[1] == who.WATCH_TIMES
    found, number = _watch(track, [there], [there], *[[there, other]] * 6, pause=6.0)
    assert number == 2 + who.WATCH_TIMES and found.point == there
    assert _watch(track, [there], [there], *[[there, (4.5, 0.0)]] * 6, pause=6.0)[1] is None, "двое на равных"


@pytest.mark.parametrize(
    "stride, robot, looked, found",
    [
        ((0.0, 0.0), (2.0, 0.0), False, False),
        ((0.0, 0.0), (2.0, 0.0), True, True),
        ((0.5, 0.0), EYE, False, False),
        ((0.5, 0.0), (2.0, 0.0), False, True),
    ],
    ids=["stands", "stands_robot_looked_around", "walks_robot_is_far", "walks_robot_is_there"],
)
def test_aside_from_his_road(stride, robot, looked, found):
    """Издали тот, мимо кого он прошёл, выглядит так же, как он сам, если бы свернул, а стоят чужие повсюду."""
    track = _looked_around(_walked(*WALK)) if looked else _walked(*WALK)
    seen = [[who.ahead((5.0, 2.0), stride, number)] for number in range(6)]
    assert (_watch(track, *seen, pause=3.0, robot=robot)[1] is not None) == found


def test_between_two_alike_the_robot_does_not_guess():
    track = _looked_around(_walked(*WALK))
    assert _watch(track, *[[(5.0, 2.0), (5.0, -2.2)]] * 8, pause=3.0)[1] is None
    found, _number = _watch(track, *[[(5.0, 2.0), (5.0, -3.6)]] * 8, pause=3.0)
    assert found.point == (5.0, 2.0) and [other.stranger for other in found.others] == [True]


def test_seen_twice_on_the_way_he_is_one_person_and_not_two_alike():
    glimpse, later = [[(4.0, 0.0)], [(4.5, 0.0)]], [[(7.5, 0.0)], [(8.0, 0.0)], [(8.5, 0.0)]]
    found, number = _watch(_walked(*WALK), *glimpse, *[[]] * 5, *later, pause=6.0)
    assert number == 2 + 5 + who.WATCH_TIMES and found.point == (8.5, 0.0)


def test_who_came_to_his_road_from_the_side_is_a_stranger():
    track = _looked_around(_walked(*WALK))
    crossing = [[(4.5, -2.5 + 0.5 * step)] for step in range(10)]
    assert _watch(track, *crossing, pause=2.0)[1] is None
    turned = [[(4.5, 2.0 + 0.5 * step)] for step in range(10)]
    assert _watch(track, *turned, pause=2.0)[1] is not None, "идёт от его дороги - это он свернул"


def test_where_he_could_not_have_got_to_there_is_somebody_else():
    track, place = _looked_around(_walked(*WALK)), (4.0, 2.9)
    assert _watch(track, *[[place]] * 8, pause=1.0)[1] is None
    assert _watch(track, *[[place]] * 8, pause=6.0)[1] == who.WATCH_TIMES


def test_while_the_lidar_sees_him_on_his_place_nobody_else_is_him():
    standing, near = _walked(*STAND), (1.5, 0.0)
    looked = _looked_around(standing)
    assert _watch(looked, *[[(3.0, 1.5)]] * 8, pause=3.0, robot=near, around=STAYS)[1] is None
    assert _watch(looked, *[[(3.0, 1.5)]] * 8, pause=3.0, robot=near)[1] == who.WATCH_TIMES
    assert _watch(standing, [(3.1, 0.1)], pause=10.0, around=STAYS)[1] == 1, "а сам он - сразу, сколько бы ни стоял"


def test_a_glimpse_is_soon_forgotten():
    """Мелькнуло раз - могла ошибиться камера. Пока робот это помнит, тот, кто стоит, - один из двоих."""
    glimpse, stands = (5.0, -2.0), (5.0, 2.0)
    track, _number = _watch(_looked_around(_walked(*WALK)), [glimpse], pause=6.0)
    found, number = _watch(track, *[[stands]] * 30, pause=6.5)
    assert number == 2 * who.GLIMPSE_KEEP_S + 1 and found.point == stands


def test_he_flashed_in_a_doorway_and_stands_further_on():
    """Дошёл, встал в стороне от дороги. Где мелькнул, пусто, дальше один человек - он; двое - не угадать."""
    track, _number = _watch(_walked(*WALK), [(4.3, 0.3)], pause=6.0)
    his, other = (6.5, 2.5), (6.5, -2.5)
    assert _watch(track, *[[his]] * 8, pause=9.0)[1] is None, "там, где он мелькнул, ещё кто-то есть"
    found, number = _watch(_left(track), *[[his]] * 8, pause=9.0)
    assert number == who.WATCH_TIMES and found.point == his
    assert _watch(_left(track), *[[his, other]] * 8, pause=9.0)[1] is None


def test_nobody_is_recognised_where_he_no_longer_stands():
    track, number = _watch(_walked(*WALK), *[[(5.0, 2.0)]] * 4, pause=6.0)
    assert number is None, "стоит в стороне, а робот ещё не осмотрелся"
    assert _watch(_looked_around(track), [], pause=8.0)[1] == 1
    assert _watch(_looked_around(_left(track)), [], pause=8.0)[1] is None


@pytest.mark.parametrize(
    "unseen, number",
    [(0.0, None), (2.5, None), (3.5, who.WATCH_TIMES), (math.inf, who.WATCH_TIMES)],
    ids=["by_his_road", "as_far_as_he_is", "clearly_further", "nobody"],
)
def test_the_robot_looks_around_no_longer_than_it_has_to(unseen, number):
    """Он встал в 2 м от дороги. Тот, кого камера ещё не показала, может стоять только дальше - смотреть незачем."""
    there = [[(5.0, 2.0)]] * 8
    assert _watch(_walked(*WALK), *there, pause=6.0, around=who.Around(unseen=unseen))[1] == number


def test_a_step_aside_soon_is_the_same_stranger_and_later_is_another_one():
    """Чей ход ещё не ясен, тот мог шагнуть, но недолго: иначе чужой забрал бы наблюдение, а это - он."""
    track, _number = _watch(_walked(*WALK), [(4.0, 0.0), (4.5, 1.0)])
    assert len(_watch(track, [(4.5, 1.7)])[0].others) == 1
    assert len(_watch(track, [(4.5, 1.7)], pause=1.0 + who.GLIMPSE_S)[0].others) == 2


def test_the_robot_looks_for_him_and_does_not_drive_to_a_stranger():
    """Он свернул за угол, а на виду остался тот, кто стоял рядом: робот едет искать, а не к нему."""
    stranger, corner = (4.5, 1.2), [(4.2, 0.1 * step) for step in range(-30, -5)]
    track, _number = _watch(_walked(*WALK), [(4.0, 0.0), stranger])
    track, options = replace(track, solid_at=track.seen_at), set()
    for step in range(1, 9):
        now = track.stamp + step / 2.0
        seen = [who.Candidate(stranger, now)]
        track, plan = fl.step(track, seen, (1.5, 0.0), 0.0, ap.STOP_DISTANCE_M, [*corner, stranger], now)
        options.add(None if plan is None else plan.option)
    assert options == {None, fl.OPTION_HIDDEN} and track.point != stranger


# ---------------------------------------------------------------- ход


def _pace(*points):
    return who.going([who.Candidate(point, index / 2.0, eye=EYE) for index, point in enumerate(points)]).pace


def test_his_pace_is_judged_by_several_frames():
    assert _pace((2.0, 0.0)) is None and _pace((2.0, 0.0), (2.1, 0.0)) is None, "рано судить"
    assert _pace(*WALK) == pytest.approx((1.0, 0.0))
    assert _pace((2.0, 0.0), (2.1, 0.0), (2.0, 0.05), (2.05, 0.0)) == who.STANDS


def test_he_stood_and_took_a_step_so_he_walks():
    assert _walked(*STAND, (3.6, 0.0)).velocity == pytest.approx((1.2, 0.0))
    assert _walked(*STAND, (3.2, 0.0)).velocity == who.STANDS


def test_an_old_frame_does_not_move_him():
    track = _walked(*WALK)
    late = who.advance(track, who.Candidate((3.0, 0.4), 1.0), seen_at=9.0)
    assert (late.point, late.velocity, late.steps) == (track.point, track.velocity, track.steps)
    assert late.seen_at == 9.0


def test_far_away_the_same_shift_is_the_camera():
    """Глубина OAK-D: в 7 м точка стоящего гуляет вдоль луча на полметра."""
    shift = ((0.0, 0.0), (0.25, 0.0), (0.4, 0.0), (0.5, 0.0))
    assert _pace(*((2.0 + x, y) for x, y in shift)) == pytest.approx((0.33, 0.0), abs=0.05)
    assert _pace(*((7.0 + x, y) for x, y in shift)) == who.STANDS


def test_far_away_an_even_walk_is_still_a_walk():
    """Прошёл в 7 м меньше ошибки камеры, но все точки легли на прямую - идёт. Дрожат - стоит."""

    def came(*places):
        track, _number = _watch(_walked(*WALK), *([(7.0, place)] for place in places), pause=3.0)
        return track.others[0].came

    assert came(2.5, 2.25, 2.0, 1.75) == pytest.approx((0.0, -0.5))
    assert came(2.5, 2.1, 2.2, 1.75) == who.STANDS


def test_after_a_turn_the_pace_is_the_new_one():
    pace = _pace((2.0, 0.0), (2.5, 0.0), (3.0, 0.0), (3.0, 0.5), (3.0, 1.0), (3.0, 1.5))
    assert pace == pytest.approx((0.0, 1.0)) and math.isclose(math.hypot(*pace), 1.0)
