"""#7023, #7059: «за мной» за углом - робот едет по следу человека, а скрывшегося ищет там, где видел его последним.

Контракт (``core.follow``; точки лидара и человека - в карте):
  1. Человек виден: цель на прямой, если корпус проходит по ней почти до него; иначе - на его следе, не ближе
     ``stop_m`` к нему и не ближе ``BODY_M`` к стене. Курс - на человека, но не носом в стену; где корпусу не
     повернуться - вдоль следа.
  2. Скрылся - шёл или его место опустело, а лидар его видел: робот едет туда, где видел его последним, и до
     ``ONWARD_M`` дальше, если там не повернуться. Пока то место закрыто углом, цель - перед ним. Не нашёл -
     осматривается, и только потом он потерян.
  3. Свежего лидара нет - как до #7023: цель только на прямой, скрывшегося робот не ищет.
  4. Человек виден, а робот стоит вдали от цели дольше ``NO_WAY_S`` - пути к ней нет. У цели он стоит сколько угодно.
  5. Камера врёт о дальности и пропускает кадры (#7059): от того, кто не успел бы дойти до робота, он не
     отворачивается; ищет там, куда человек успел дойти, пока видно, что по дороге пусто; в его ходе стена - он
     свернул. Осмотрелся и не нашёл - проезжает по его ходу ещё раз и осматривается снова.
Тул с этими целями - в ``test_issue_6036_follow_person.py``.
"""

import math
from dataclasses import replace
from pathlib import Path

import pytest
import yaml

from rob_box_mcp_tools.core import approach as ap
from rob_box_mcp_tools.core import follow as fl
from rob_box_nav_common.tf_lookup import RigidTransform

pytestmark = pytest.mark.unit

STOP_M = ap.STOP_DISTANCE_M
_NAV2_PARAMS = Path(__file__).resolve().parents[4] / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"


def _line(*route, step=0.05):
    """Точки ломаной через ``step`` м: стена, как её видит лидар, или дорога человека."""
    points = [route[0]]
    for (x0, y0), (x1, y1) in zip(route, route[1:]):
        pieces = round(math.dist((x0, y0), (x1, y1)) / step)
        points += [(x0 + (x1 - x0) * k / pieces, y0 + (y1 - y0) * k / pieces) for k in range(1, pieces + 1)]
    return points


def _walked(*route, speed=0.5, solid=True):
    """Трек человека, прошедшего по ломаной: два кадра в секунду, как на стенде. ``solid`` - его видел и лидар."""
    points = _line(*route, step=speed / 2.0)
    track = fl.Track(points[0], 0.0, 0.0)
    for index, point in enumerate(points[1:], 1):
        track = fl.advance(track, fl.Candidate(point, index / 2.0), seen_at=index / 2.0)
    return replace(track, solid_at=track.seen_at) if solid else track


def _gap(obstacles, point):
    return min(math.dist(point, obstacle) for obstacle in obstacles)


def _hidden(track, robot, obstacles, yaw=0.0):
    """Шаг, на котором ясно, что человек скрылся."""
    return fl.step(track, [], robot, yaw, STOP_M, obstacles, track.seen_at + fl.HIDDEN_S + 0.1)


def _search(track, robot, obstacles):
    """Погоня до «потерял»; робот на каждом шаге сразу там, куда послан. -> цели без повторов: (вид, место, курс)."""
    now, yaw, goals = track.seen_at, 0.0, []
    while not fl.lost(track, now):
        now += 0.25
        track, plan = fl.step(track, [], robot, yaw, STOP_M, obstacles, now)
        if plan is not None:
            robot, yaw = plan.goal, plan.heading
            if (plan.option, robot, yaw) not in goals[-1:]:
                goals.append((plan.option, robot, yaw))
    return goals


#: Угол мира ``turn90`` стенда слежения: коридоры 1.2 м, человек идёт вдоль x и сворачивает налево на x = 3.6.
CORNER = _line((-1.0, -0.6), (4.2, -0.6), (4.2, 4.5)) + _line((-1.0, 0.6), (3.0, 0.6), (3.0, 4.5))


def _wall_with_door(half_width):
    """Стена поперёк хода на x = 2 с проёмом шириной ``2 * half_width``."""
    return _line((2.0, half_width), (2.0, 3.0)) + _line((2.0, -half_width), (2.0, -3.0))


# ---------------------------------------------------------------- человек виден


def test_behind_a_corner_the_goal_is_on_his_path_and_not_in_the_wall():
    track, robot = _walked((1.5, 0.0), (3.6, 0.0), (3.6, 1.6)), (2.0, 0.0)
    straight = ap.plan_approach(robot, 0.0, track.point, STOP_M, slack_m=0.0)
    assert _gap(CORNER, straight.goal) < fl.BODY_M, "на прямой до него - стена угла: здесь слежение и рвалось"
    plan = fl.aim(track, robot, 0.0, STOP_M, CORNER)
    assert (plan.option, plan.turn_only) == (fl.OPTION_TRAIL, False)
    assert plan.goal == pytest.approx((3.6, 0.35), abs=0.1)
    assert plan.heading == pytest.approx(math.pi / 2.0, abs=0.01), "лицом к человеку"
    assert math.dist(plan.goal, track.point) >= STOP_M


def test_the_robot_does_not_turn_its_nose_into_the_wall_of_the_corner():
    """Стенд 23.12.2026: человек только свернул, сама точка на прямой свободна, но робот встал в ней носом к стене угла,
    и контроллер оборвал слежение."""
    track, robot = _walked((1.5, 0.0), (3.6, 0.0), (3.6, 0.65)), (1.9, 0.0)
    straight = ap.plan_approach(robot, 0.0, track.point, STOP_M, slack_m=0.0)
    assert fl.clear(CORNER, robot, straight.goal, fl.BODY_M)
    plan = fl.aim(track, robot, 0.0, STOP_M, CORNER)
    assert plan.option == fl.OPTION_TRAIL and plan.goal == pytest.approx((2.6, 0.0), abs=0.1)
    nose = plan.goal[0] + fl.NOSE_M * math.cos(plan.heading), plan.goal[1] + fl.NOSE_M * math.sin(plan.heading)
    assert _gap(CORNER, nose) >= fl.BODY_M
    towards_him = math.atan2(track.point[1] - plan.goal[1], track.point[0] - plan.goal[0])
    assert 0.35 < plan.heading < towards_him, "к человеку - насколько пускает стена"


def test_he_walks_close_to_a_wall_and_the_robot_keeps_off_it():
    wall = _line((0.0, 0.25), (6.0, 0.25))
    track = _walked((1.0, 0.0), (4.0, 0.0))
    plan = fl.aim(track, (2.0, -0.17), 0.0, STOP_M, wall)
    assert plan.option == fl.OPTION_TRAIL and plan.goal == pytest.approx((2.8, 0.25 - fl.WALL_M), abs=0.05)
    assert plan.heading == pytest.approx(0.0, abs=0.01)


@pytest.mark.parametrize("offset", [-0.02, 0.0, 0.02])
def test_a_wall_across_the_path_keeps_the_robot_on_its_side(offset):
    """Место на следе - прямо в стене: от неё робот отодвигается к себе, а не к человеку за ней."""
    wall = _line((1.8 + offset, -2.0), (1.8 + offset, 2.0))
    plan = fl.aim(_walked((2.6, 0.0), (3.0, 0.0)), (0.0, 0.0), 0.0, STOP_M, wall)
    assert plan.goal[0] <= 1.8 + offset - fl.BODY_M and _gap(wall, plan.goal) >= fl.BODY_M


def test_between_two_walls_there_is_no_place_for_the_robot():
    """Человек протиснулся в щель 0.6 м: в ней робот не встаёт, а перед ней - да."""
    track = _walked((0.5, 0.0), (3.0, 0.0))
    plan = fl.aim(track, (0.5, 0.0), 0.0, STOP_M, _wall_with_door(0.3))
    assert plan.option == fl.OPTION_TRAIL and plan.goal[0] < 2.0 - fl.BODY_M + 0.2
    assert _gap(_wall_with_door(0.3), plan.goal) >= fl.BODY_M


@pytest.mark.parametrize("obstacles", [[], _line((0.0, 0.4), (4.0, 0.4)), None],
                         ids=["empty", "wall_beside", "no_lidar"])
def test_the_straight_line_stays_where_the_body_passes(obstacles):
    track = _walked((1.5, 0.0), (4.0, 0.0))
    straight = ap.plan_approach((0.0, 0.0), 0.0, track.point, STOP_M, slack_m=0.0)
    assert fl.aim(track, (0.0, 0.0), 0.0, STOP_M, obstacles) == straight


def test_without_a_fresh_scan_the_goal_is_on_the_line_even_at_a_corner():
    track = _walked((1.5, 0.0), (3.6, 0.0), (3.6, 1.6))
    assert fl.aim(track, (2.0, 0.0), 0.0, STOP_M, None).option == ap.OPTION_DIRECT


def test_in_a_doorway_the_robot_looks_along_the_path():
    """Проём 0.9 м: корпус проходит, а повернуться к человеку не может - такой курс контроллер счёл бы упором."""
    track = _walked((1.5, 0.0), (3.0, 0.0), (3.0, 0.75))
    plan = fl.aim(track, (0.5, 0.0), 0.0, STOP_M, _wall_with_door(0.45))
    assert plan.option == fl.OPTION_TRAIL and plan.goal == pytest.approx((2.0, 0.0), abs=0.1)
    assert plan.heading == pytest.approx(0.0, abs=0.01)


def test_near_the_person_the_robot_turns_to_him_only_where_it_can():
    track = _walked((1.5, 0.0), (2.5, 0.0), (2.5, 0.5))
    doorway = fl.aim(track, (2.0, 0.0), 0.1, STOP_M, _wall_with_door(0.45))
    assert (doorway.goal, doorway.heading, doorway.option) == ((2.0, 0.0), 0.1, ap.OPTION_TURN)
    assert fl.aim(track, (2.0, 0.0), 0.1, STOP_M, []).heading == pytest.approx(math.pi / 4.0)


def test_the_path_is_sampled_bounded_and_does_not_grow_while_he_stands():
    track = _walked((0.0, 0.0), (12.0, 0.0), speed=0.3)
    assert len(track.trail) == fl.TRAIL_POINTS
    assert min(math.dist(a, b) for a, b in zip(track.trail, track.trail[1:])) > fl.TRAIL_STEP_M - 1e-6
    standing = short = _walked((0.0, 0.0), (2.0, 0.0))
    for index in range(1, 20):
        shaken = fl.Candidate((2.0 + 0.05 * (index % 2), 0.0), short.stamp + index / 2.0)
        standing = fl.advance(standing, shaken, shaken.stamp)
    assert len(standing.trail) <= len(short.trail) + 1


# ---------------------------------------------------------------- скрылся


def test_he_went_around_the_corner_and_the_robot_goes_to_look():
    track, robot = _walked((1.5, 0.0), (3.6, 0.0), (3.6, 1.0)), (2.0, 0.0)
    waiting, plan = fl.step(track, [], robot, 0.0, STOP_M, CORNER, track.seen_at + fl.HIDDEN_S)
    assert plan is None and waiting.course is None, "детектор пропустил кадр-другой - едем к прежней цели"
    track, before = _hidden(track, robot, CORNER)
    assert before.option == fl.OPTION_HIDDEN and before.goal == pytest.approx((3.6, 0.3), abs=0.1)
    assert math.dist(before.goal, track.point) >= ap.MIN_GOAL_GAP_M, "в карте Nav2 он там ещё стоит - пути туда нет"
    track, plan = fl.step(track, [], (3.0, 0.0), 0.5, STOP_M, CORNER, track.seen_at + 3.0)
    assert plan.option == fl.OPTION_HIDDEN and plan.goal == pytest.approx(track.point), "место открылось - можно туда"
    assert plan.heading == pytest.approx(math.pi / 2.0, abs=0.1), "лицом туда, куда он шёл"
    assert _gap(CORNER, plan.goal) >= fl.TURN_M


def test_the_robot_stays_where_the_hidden_place_is_too_close_to_drive():
    """Он шагнул за шкаф рядом с роботом: места впереди нет - робот только смотрит туда."""
    cupboard = _line((1.5, 0.3), (1.5, 1.5))
    _track, plan = _hidden(_walked((1.2, -0.5), (1.6, 0.6)), (1.05, 0.2), cupboard)
    assert plan.turn_only and plan.goal == (1.05, 0.2)


def test_a_standing_person_is_looked_for_only_when_his_place_is_empty():
    track = replace(_walked((1.5, 0.0), (3.0, 0.0)), velocity=(0.05, 0.0))
    still, plan = _hidden(track, (1.0, 0.0), [(2.85, 0.0)])
    assert plan is None and still.course is None, "стоит на месте - его пропускает камера"
    _track, plan = _hidden(track, (1.0, 0.0), [])
    assert plan.option == fl.OPTION_HIDDEN and plan.goal == pytest.approx((3.0, 0.0))


def test_what_the_lidar_has_not_seen_is_not_chased():
    """Картинка на стене, отражение, мяч на полу (``follow_object``): за ними за угол робот не едет, а ждёт."""
    track = _walked((1.5, 0.0), (3.6, 0.0), (3.6, 1.0), solid=False)
    assert _hidden(track, (2.0, 0.0), CORNER)[1] is None
    near = fl.Candidate((3.6, 1.0), track.stamp + 0.5)
    for obstacles, solid in (([(3.6, 0.85)], True), ([(3.6, 0.5)], False), (None, False)):
        seen, _plan = fl.step(track, [near], (2.0, 0.0), 0.0, STOP_M, obstacles, 50.0)
        assert (seen.solid_at == 50.0) is solid


def test_without_a_fresh_scan_the_hidden_person_is_waited_for():
    hidden, plan = _hidden(_walked((1.5, 0.0), (3.6, 0.0), (3.6, 1.0)), (2.0, 0.0), None)
    assert plan is None and hidden.course is None


@pytest.mark.parametrize("beside, beyond", [(0.0, 0.6), (0.2, 0.8)], ids=["middle", "near_the_jamb"])
def test_behind_a_door_the_robot_drives_on_to_where_it_can_turn(beside, beyond):
    """Дверь 0.8 м, он прошёл её и скрылся: в проёме робот не повернётся, а сразу за ним - да."""
    door = _wall_with_door(0.4)
    track, plan = _hidden(_walked((1.0, beside), (2.25, beside), speed=0.2), (0.5, 0.0), door)
    assert plan.option == fl.OPTION_HIDDEN and plan.goal == pytest.approx((2.0 + beyond, beside), abs=0.1)
    assert _gap(door, plan.goal) >= fl.TURN_M and math.dist(plan.goal, track.point) <= fl.ONWARD_M


def test_the_robot_does_not_drive_further_than_it_has_to():
    track = replace(_walked((1.0, 0.0), (3.0, 0.0)), velocity=(0.05, 0.0))
    _track, plan = _hidden(track, (1.0, 0.0), _line((3.6, -2.0), (3.6, 2.0)))
    assert plan.goal == pytest.approx((3.0, 0.0)), "за 0.6 м до стены повернуться можно - дальше не надо"


def test_somebody_standing_right_behind_the_corner_is_not_run_into():
    legs = (3.6, 1.3)
    _track, plan = _hidden(_walked((1.5, 0.0), (3.6, 0.0), (3.6, 1.0)), (2.0, 0.0), CORNER + [legs])
    assert plan.option == fl.OPTION_HIDDEN and math.dist(plan.goal, legs) >= STOP_M - fl.PATH_STEP_M


def test_he_walked_past_the_robot_and_it_looks_after_him():
    track, plan = _hidden(_walked((3.5, 0.0), (2.25, 0.0)), (1.5, 0.0), [])
    assert (plan.option, plan.goal) == (fl.OPTION_LOOK, (1.5, 0.0))
    assert abs(plan.heading) == pytest.approx(math.pi)


def test_the_course_is_kept_when_the_robot_passes_the_place():
    """Точка осталась позади, но человек ушёл вперёд: робот не решает, что тот прошёл мимо него назад."""
    track, _plan = _hidden(_walked((1.5, 0.0), (3.0, 0.0)), (1.0, 0.0), [])
    track, plan = fl.step(track, [], (3.3, 0.0), 0.0, STOP_M, [], track.seen_at + 10.0)
    assert (plan.option, plan.heading) == (fl.OPTION_HIDDEN, 0.0)


def test_seen_again_means_not_hidden():
    track, _plan = _hidden(_walked((1.5, 0.0), (3.6, 0.0), (3.6, 1.0)), (2.0, 0.0), CORNER)
    again = fl.Candidate((3.6, 2.5), track.stamp + 4.0)
    track, plan = fl.step(track, [again], (3.4, 0.4), 1.0, STOP_M, CORNER, track.seen_at + 4.0)
    assert (track.course, track.looks, track.point) == (None, None, again.point) and plan.option != fl.OPTION_HIDDEN


# ---------------------------------------------------------------- камера врёт и пропускает кадры (#7059)


@pytest.mark.parametrize("legs, place", [([(4.9, 0.0)], (3.5, 0.0)), ([], (5.0, 0.0))], ids=["he_is_there", "empty"])
def test_the_robot_does_not_turn_away_from_somebody_standing_far_away(legs, place):
    """В 5 м точка стоящего гуляет на 0.2 м, и «скорость» смотрит к роботу. Дойти до робота он бы не успел."""
    track = replace(_walked((4.8, 0.0), (5.0, 0.0)), velocity=(-0.3, 0.05))
    _track, plan = _hidden(track, (0.0, 0.0), legs)
    assert plan.option == fl.OPTION_HIDDEN and plan.goal == pytest.approx(place, abs=0.1)
    assert plan.heading == pytest.approx(0.0, abs=0.01), "лицом к нему"


def test_he_is_looked_for_as_far_as_he_could_walk():
    """Камера ослепла за метр до угла: искать не там, где видели, а куда он дошёл, - дальше сам угол и откроется."""
    track, robot = _walked((1.5, 0.0), (2.6, 0.0)), (1.0, 0.0)
    hidden, plan = _hidden(track, robot, CORNER)
    assert hidden.point == pytest.approx((3.4, 0.0), abs=0.11) and plan.goal[0] >= hidden.point[0]
    hidden, _plan = _hidden(track, robot, CORNER + [(3.1, 0.1)])
    assert hidden.point[0] <= 3.1 - fl.PERSON_M, "там кто-то стоит - дальше он не прошёл"


def test_a_wall_across_his_course_means_he_has_turned():
    """После поворота его увидели раз, и сглаженный ход ещё смотрит в стену угла: в коридор, а не носом в стену."""
    track = replace(_walked((1.5, 0.0), (3.6, 0.0), (3.6, 0.25)), velocity=(0.45, 0.1))
    _track, plan = _hidden(track, (2.5, 0.0), CORNER)
    assert math.radians(65.0) < plan.heading < math.radians(100.0)


def test_something_narrow_on_his_course_may_be_himself():
    track = _walked((1.0, 0.0), (3.0, 0.0))
    _track, plan = _hidden(track, (1.0, 0.0), _line((3.6, -0.2), (3.6, 0.2)))
    assert plan.heading == pytest.approx(0.0, abs=0.01)


def test_not_found_means_drive_on_once_and_look_again():
    goals = _search(_walked((1.5, 0.0), (3.6, 0.0), (3.6, 1.0)), (2.0, 0.0), CORNER)
    looks = [fl.OPTION_LOOK] * 3
    assert [goal[0] for goal in goals] == [fl.OPTION_HIDDEN] * 2 + looks + [fl.OPTION_HIDDEN] + looks
    assert goals[1][1] == pytest.approx((3.6, 1.0)) and goals[5][1] == pytest.approx((3.6, 2.0), abs=0.1)


# ---------------------------------------------------------------- осмотреться и потерять


def test_the_robot_looks_around_starting_from_the_roomier_side():
    """Человек дошёл до развилки: справа стена в 0.8 м, слева коридор."""
    junction = _line((3.6, 4.0), (3.6, -0.8), (0.0, -0.8)) + _line((0.0, 0.8), (2.4, 0.8), (2.4, 4.0))
    arrived, left, right, forward = _search(_walked((1.0, 0.0), (3.0, 0.0)), (1.0, 0.0), junction)
    assert arrived[:2] == (fl.OPTION_HIDDEN, pytest.approx((3.1, 0.0))), "ближе к стене ему не повернуться"
    assert [look[0] for look in (left, right, forward)] == [fl.OPTION_LOOK] * 3
    assert [look[2] for look in (left, right, forward)] == pytest.approx([math.pi / 2.0, -math.pi / 2.0, 0.0])


@pytest.mark.parametrize(
    "obstacles",
    [_line((0.0, 0.4), (6.0, 0.4)) + _line((0.0, -0.4), (6.0, -0.4)), [(2.95, 0.0)]],
    ids=["no_room_to_turn", "somebody_is_there"],
)
def test_the_robot_does_not_look_around(obstacles):
    """Негде повернуться - или на его месте кто-то есть (он сам, камера его пропускает): отворачиваться незачем."""
    goals = _search(_walked((1.0, 0.0), (3.0, 0.0)), (1.0, 0.0), obstacles)
    assert [option for option, _place, _heading in goals] == [fl.OPTION_HIDDEN]


def test_he_is_not_lost_while_the_robot_moves_but_not_forever():
    track = fl.Track((3.0, 0.0), 0.0, seen_at=100.0, robot=(0.0, 0.0, 0.0), moved_at=150.0)
    assert not fl.lost(track, 150.0 + fl.LOST_S) and fl.lost(track, 150.1 + fl.LOST_S)
    assert fl.lost(replace(track, moved_at=100.0 + fl.SEARCH_S), 100.1 + fl.SEARCH_S)
    for pose, moved_at in (((0.02, 0.0), 0.05), 150.0), (((0.1, 0.0), 0.0), 152.0), (((0.0, 0.0), 0.2), 152.0):
        moved, _plan = fl.step(track, [], *pose, STOP_M, None, 152.0)
        assert moved.moved_at == moved_at


# ---------------------------------------------------------------- человек виден, а пути нет


def _watched(track, person, robot, obstacles, seconds, speed=0.0):
    """Человек стоит на ``person`` и виден ``seconds`` секунд, робот едет к нему на ``speed`` м/с. -> трек, часы."""
    now = track.seen_at
    for _ in range(round(seconds * 2.0)):
        now += 0.5
        robot = robot[0] + speed * 0.5, robot[1]
        track, _plan = fl.step(track, [fl.Candidate(person, now)], robot, 0.0, STOP_M, obstacles, now)
        assert not fl.lost(track, now)
    return track, now


def test_a_robot_that_stands_far_from_the_goal_has_no_way():
    """Человек прошёл щелью уже корпуса: планировщик пути не даёт, и робот стоял бы молча до конца срока."""
    track, narrow, robot = _walked((1.0, 0.0), (5.0, 0.0)), _wall_with_door(0.25), (1.5, 0.0)
    track, now = _watched(track, track.point, robot, narrow, fl.NO_WAY_S)
    assert not fl.no_way(track, now) and fl.no_way(track, now + 1.0)
    crawling, now = _watched(track, track.point, robot, narrow, 20.0, speed=0.02)
    assert not fl.no_way(crawling, now), "едет, пусть и медленно"


@pytest.mark.parametrize("person, obstacles", [((2.6, 0.0), []), ((3.0, 0.0), _wall_with_door(0.25))],
                         ids=["дошёл до человека", "ближе не подъехать"])
def test_at_the_goal_the_robot_stands_as_long_as_he_does(person, obstacles):
    track, now = _watched(_walked((1.0, 0.0), person), person, (1.5, 0.0), obstacles, 60.0)
    assert not fl.no_way(track, now + fl.NO_WAY_S)
    away, now = _watched(track, (person[0] + 1.0, 0.0), (1.5, 0.0), [], 5.0)
    assert not fl.no_way(away, now), "человек пошёл дальше: время идёт с этой минуты, а не с начала стоянки"


def test_before_the_first_pose_of_the_robot_nothing_is_known():
    assert not fl.no_way(fl.Track((3.0, 0.0), 0.0, 0.0), 100.0)


def test_the_gate_grows_the_way_he_walked_and_not_back():
    """Пока робот ехал к углу, человек ушёл на метры вперёд или свернул; сзади него за это время - кто-то другой."""
    track = fl.Track((3.6, 1.0), 0.0, 0.0, velocity=(0.0, 0.5))
    for place, his in (((3.6, 7.0), True), ((-1.4, 1.5), True), ((3.6, -3.0), False), ((3.6, 9.0), False)):
        assert (fl.associate(track, [fl.Candidate(place, 8.0)]) is not None) is his


# ---------------------------------------------------------------- корпус и лидар


def test_the_room_the_body_needs_is_the_one_nav2_uses():
    """Цель ближе к стене, чем контур Nav2 с запасом, планировщик отверг бы; лишний запас закрыл бы двери."""
    params = yaml.safe_load(_NAV2_PARAMS.read_text(encoding="utf-8"))
    for name in ("local_costmap", "global_costmap"):
        costmap = params[name][name]["ros__parameters"]
        padding, footprint = costmap["footprint_padding"], yaml.safe_load(costmap["footprint"])
        front, side = max(x for x, _y in footprint), max(abs(y) for _x, y in footprint)
        corner = max(math.hypot(abs(x) + padding, abs(y) + padding) for x, y in footprint)
        assert side + padding <= fl.BODY_M < side + padding + 0.05
        assert corner <= fl.TURN_M < corner + 0.05
        assert front + 0.2 <= fl.NOSE_M + 0.01, "сторож: 0.20 м перед носом (proximity.Thresholds.stop_m)"
        assert side + 0.08 <= fl.WALL_M, "сторож: 0.08 м сбоку (side_stop_m)"


def test_obstacle_points_are_in_the_map_and_without_the_robot_itself():
    laser = RigidTransform(translation=(0.1, 0.0, 0.2), rotation=(0.0, 0.0, 0.0, 1.0))
    scan = ap.Scan("laser", 0.0, math.pi / 2.0, 0.05, 12.0, (2.0, 0.3, math.inf, 0.2))
    points = fl.obstacle_points(scan, laser, (5.0, 1.0), math.pi / 2.0)
    assert len(points) == 1 and points[0] == pytest.approx((5.0, 3.1))
