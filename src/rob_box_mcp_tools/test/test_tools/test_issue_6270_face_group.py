"""#6270: ``face_group`` - повернуться на месте к людям рядом (гид).

Просьба ``vector3`` после пробы гида на стенде 19.12.2026: слепой разворот на 180° не знает, где гости. Контракт:

  1. люди - точки скана там, где на карте свободно (стены и мебель карты людьми не считаются), две ноги - один человек;
  2. разворот - к тем, кто у следа робота (шли следом); там никого - к группе по направлению у следа, иначе к самой
     большой; ``expected`` - к стольким ближайшим из них, люди со всех сторон - к ближнему (стенд №92: у аудитории
     101 среднее всех повернуло робота к трём студентам, а гость стоял позади; №93: группы сцеплялись цепочкой);
  3. людей не видно (или нечем смотреть) - разворот на 180°, ``source=default``; уже смотрим на них - не поворачиваемся;
  4. ``turn=false`` - только счёт и где они, без поворота; поворот - действием ``spin``, как у ``move_direction``.
"""

import importlib.util
import math
import sys
import types
from pathlib import Path
from unittest.mock import MagicMock

import pytest

from rob_box_mcp_tools import map_pose as mp
from rob_box_mcp_tools.core import approach as ap
from rob_box_mcp_tools.core import face_group as fg

_PKG = Path(__file__).resolve().parents[2] / "rob_box_mcp_tools"

#: Комната 12×8 м, сетка 5 см, стены по краю; робот в (6; 4) курсом 0 (на +X).
ROOM_W, ROOM_H, RES = 12.0, 8.0, 0.05
ROBOT = (6.0, 4.0)
LEG_R = 0.06


def _grid(boxes=()):
    width, height = int(ROOM_W / RES), int(ROOM_H / RES)
    data = [0] * (width * height)
    for j in range(height):
        for i in range(width):
            x, y = (i + 0.5) * RES, (j + 0.5) * RES
            wall = x < 0.1 or y < 0.1 or x > ROOM_W - 0.1 or y > ROOM_H - 0.1
            inside = any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in boxes)
            if wall or inside:
                data[j * width + i] = 100
    return fg.MapGrid(RES, 0.0, 0.0, width, height, data)


def _legs(x, y):
    """Человек в плоскости лидара - две ноги в 0,25 м."""
    return [(x, y - 0.125), (x, y + 0.125)]


def _cast(origin, angle, legs, boxes):
    """Дальность луча до первой ноги, ящика или стены комнаты."""
    dx, dy = math.cos(angle), math.sin(angle)
    best = math.inf
    for wall_t in (
        (0.1 - origin[0]) / dx if dx < 0 else (ROOM_W - 0.1 - origin[0]) / dx if dx > 0 else math.inf,
        (0.1 - origin[1]) / dy if dy < 0 else (ROOM_H - 0.1 - origin[1]) / dy if dy > 0 else math.inf,
    ):
        best = min(best, wall_t)
    for cx, cy in legs:
        ox, oy = cx - origin[0], cy - origin[1]
        along = ox * dx + oy * dy
        across2 = ox * ox + oy * oy - along * along
        if along > 0 and across2 <= LEG_R**2:
            best = min(best, along - math.sqrt(LEG_R**2 - across2))
    for x0, y0, x1, y1 in boxes:
        # Ящик - по шагам 1 см: проще и точнее нужного.
        t = 0.0
        while t < best:
            px, py = origin[0] + dx * t, origin[1] + dy * t
            if x0 <= px <= x1 and y0 <= py <= y1:
                best = t
                break
            t += 0.01
    return best


def _scan(people=(), boxes=(), robot=ROBOT, beams=720, yaw=0.0):
    """Скан в кадре лидара робота курсом ``yaw``: луч ``a`` идёт в карте под углом ``a + yaw``."""
    legs = [leg for person in people for leg in _legs(*person)]
    increment = 2 * math.pi / beams
    ranges = [_cast(robot, -math.pi + k * increment + yaw, legs, boxes) for k in range(beams)]
    return ap.Scan(frame_id="laser", angle_min=-math.pi, angle_increment=increment, range_min=0.1, range_max=12.0,
                   ranges=ranges)


class _Identity:
    def apply(self, point):
        return point


def _points(scan, robot=ROBOT, yaw=0.0):
    from rob_box_mcp_tools.core import approach as core_ap  # noqa: F401 - тот же модуль, что у тула

    points = []
    for index, value in enumerate(scan.ranges):
        if not math.isfinite(value) or not scan.range_min <= value <= scan.range_max:
            points.append(None)
            continue
        angle = scan.angle_min + index * scan.angle_increment
        points.append(ap.base_to_map((value * math.cos(angle), value * math.sin(angle)), robot, yaw))
    return points


# ---------------------------------------------------------------- ядро: кто человек


@pytest.mark.unit
def test_two_guests_behind_are_two_people_and_the_robot_turns_round():
    grid = _grid()
    people = fg.people(_points(_scan(people=[(4.3, 4.4), (4.2, 3.5)])), grid, ROBOT)
    assert len(people) == 2
    assert all(1.5 < person.distance < 2.2 for person in people)
    turn = fg.facing(people, 0.0)
    assert abs(turn) > math.radians(165)  # группа позади: разворот почти на 180°


@pytest.mark.unit
def test_walls_and_furniture_of_the_map_are_not_people():
    box = (7.0, 5.0, 7.6, 5.6)  # стол на карте
    grid = _grid(boxes=[box])
    people = fg.people(_points(_scan(people=[(8.0, 2.5)], boxes=[box])), grid, ROBOT)
    assert len(people) == 1 and math.dist((people[0].x, people[0].y), (8.0, 2.5)) < 0.15


@pytest.mark.unit
def test_expected_turns_to_the_nearest_and_all_around_turns_to_the_nearest():
    grid = _grid()
    near_left, far_right = (6.0, 5.6), (6.0, 0.9)
    people = fg.people(_points(_scan(people=[near_left, far_right])), grid, ROBOT)
    # Лидар видит ближнюю ногу (вторая за ней): до неё 1,4 и 2,9 м.
    assert [round(person.distance, 1) for person in people] == [1.4, 2.9]
    assert fg.facing(people, 0.0, expected=1) == pytest.approx(math.pi / 2, abs=0.05)
    # Двое по разные стороны: среднего направления нет - к ближнему.
    assert fg.facing(people, 0.0) == pytest.approx(math.pi / 2, abs=0.05)


@pytest.mark.unit
def test_nobody_near_means_no_direction():
    grid = _grid()
    assert fg.people(_points(_scan()), grid, ROBOT) == []
    assert fg.facing([], 0.0) is None


@pytest.mark.unit
def test_too_close_or_too_far_is_not_near():
    grid = _grid()
    people = fg.people(_points(_scan(people=[(6.4, 4.0), (11.5, 4.0)])), grid, ROBOT)
    assert people == []  # 0,4 м - корпус робота, 5,5 м - уже не рядом


#: Стенд №92 в комнате: двое гостей позади (шли следом), трое студентов справа впереди.
GUESTS = [(4.4, 4.2), (3.7, 3.7)]
STUDENTS = [(7.0, 2.9), (7.9, 2.6), (8.6, 3.0)]


@pytest.mark.unit
def test_people_split_into_groups_by_direction_across_the_back():
    people = fg.people(_points(_scan(people=GUESTS + STUDENTS)), _grid(), ROBOT)
    assert len(people) == 5
    found = sorted(sorted(person.x for person in group) for group in fg.groups(people))
    # Гости по обе стороны от 180° - одна группа через ±180°.
    assert found == [pytest.approx([3.7, 4.4], abs=0.15), pytest.approx([7.0, 7.9, 8.6], abs=0.15)]


@pytest.mark.unit
def test_the_group_on_the_trail_wins_over_a_bigger_group_of_bystanders():
    people = fg.people(_points(_scan(people=GUESTS + STUDENTS)), _grid(), ROBOT)
    # След позади: робот приехал с -X, гости шли за ним.
    turn = fg.facing(people, 0.0, trail=math.pi)
    assert abs(turn) > math.radians(170)
    assert sorted(person.x for person in fg.choose(people, math.pi)) == pytest.approx([3.7, 4.4], abs=0.15)
    # Без следа - к самой большой группе: студенты справа.
    assert math.radians(-50) < fg.facing(people, 0.0) < math.radians(-25)


@pytest.mark.unit
def test_nobody_by_the_trail_falls_back_to_the_biggest_group():
    people = fg.people(_points(_scan(people=STUDENTS)), _grid(), ROBOT)
    assert math.radians(-50) < fg.facing(people, 0.0, trail=math.pi) < math.radians(-25)


def _person(bearing_deg, distance):
    """Человек по направлению (градусы, кадр карты, робот в начале координат) и расстоянию."""
    bearing = math.radians(bearing_deg)
    return fg.Person(distance * math.cos(bearing), distance * math.sin(bearing), distance, bearing, 0.3, 6)


@pytest.mark.unit
def test_bystanders_chained_by_small_gaps_do_not_pull_the_turn():
    # Стенд №93 у аудитории 101 (исход тула): гости -110° 1,38 м и -99° 2,09 м, студент -48° 0,82 м, манекен 11°
    # 4,16 м, след -103°. Разрывы 11°, 51° и 59° сцепляли всех в одну группу - поворот уходил к среднему четверых.
    people = [_person(-48, 0.82), _person(-110, 1.38), _person(-99, 2.09), _person(11, 4.16)]
    trail = math.radians(-103)
    assert [round(math.degrees(person.bearing)) for person in fg.choose(people, trail)] == [-110, -99]
    assert math.degrees(fg.facing(people, 0.0, trail=trail)) == pytest.approx(-104.5, abs=1.0)
    assert len(fg.groups(people)) == 3  # без следа - студент и манекен отдельно от гостей


@pytest.mark.unit
def test_trail_point_is_where_the_robot_was_one_and_a_half_metres_ago():
    way = [(0.1 * step, 0.0) for step in range(31)]  # проехал 3 м по +X
    assert fg.trail_point(way, (3.0, 0.0)) == pytest.approx((1.5, 0.0))
    assert fg.trail_point(way[:11], (1.0, 0.0)) is None  # отъехал на 1 м - следа ещё нет


# ---------------------------------------------------------------- тул


@pytest.fixture
def tools(monkeypatch):
    for name in (
        "rclpy", "rclpy.action", "rclpy.qos", "geometry_msgs", "geometry_msgs.msg", "nav2_msgs", "nav2_msgs.action",
        "nav_msgs", "nav_msgs.msg", "action_msgs", "action_msgs.srv", "action_msgs.msg", "std_msgs", "std_msgs.msg",
    ):
        monkeypatch.setitem(sys.modules, name, MagicMock())
    tools_pkg = types.ModuleType("rob_box_mcp_tools.tools")
    tools_pkg.__path__ = [str(_PKG / "tools")]
    monkeypatch.setitem(sys.modules, "rob_box_mcp_tools.tools", tools_pkg)
    modules = {}
    for short in ("nav_behaviors", "navigation", "people", "approach", "face_group"):
        full = f"rob_box_mcp_tools.tools.{short}"
        monkeypatch.delitem(sys.modules, full, raising=False)
        spec = importlib.util.spec_from_file_location(full, _PKG / "tools" / f"{short}.py")
        module = importlib.util.module_from_spec(spec)
        monkeypatch.setitem(sys.modules, full, module)
        spec.loader.exec_module(module)
        modules[short] = module
    return types.SimpleNamespace(**modules)


class _Sensors:
    def __init__(self, scan):
        self._scan = scan

    def scan(self, seconds):
        return self._scan

    def transforms(self, target, sources):
        return {"laser": _Identity()} if self._scan is not None else {}


class _Map:
    def __init__(self, grid):
        self._grid = grid

    def latest(self, wait_s):
        return self._grid


class _Spin:
    def __init__(self):
        self.calls = []

    def spin(self, yaw):
        from rob_box_mcp_tools.base import MCPToolResult

        self.calls.append(yaw)
        return MCPToolResult(success=True, data={"behavior": "spin"})


class _Trail:
    def __init__(self, relative):
        self._relative = relative

    def relative(self):
        return self._relative


def _tool(tools, scan, grid, robot=ROBOT, yaw=0.0, trail=None):
    tool = object.__new__(tools.face_group.FaceGroupTool)
    tool.node = MagicMock()
    tool._pose_source = lambda: mp.MapPose(status=mp.POSE_STATUS_OK, x=robot[0], y=robot[1], theta=yaw)
    tool._sensors = _Sensors(scan)
    tool._map = _Map(grid)
    tool._trail = _Trail(trail)
    tool.behaviors = _Spin()
    tool.nav_cancel_client = None
    return tool


@pytest.mark.unit
def test_tool_turns_to_the_guests_by_lidar(tools):
    # Гости слева-сзади (около 135°): поворот налево к середине группы.
    tool = _tool(tools, _scan(people=[(4.6, 5.6), (5.1, 6.0)]), _grid())
    res = tool.execute(expected=2)
    assert res.success is True and res.data["source"] == "lidar" and res.data["people"] == 2
    (yaw,) = tool.behaviors.calls
    assert math.radians(100) < yaw < math.radians(150)
    assert res.data["turned_deg"] == round(math.degrees(yaw)) and res.data["kind"] == "turn"
    assert "налево" in res.message and "вижу 2 из 2" in res.message


@pytest.mark.unit
def test_tool_turns_round_when_nobody_is_seen(tools):
    tool = _tool(tools, _scan(), _grid())
    res = tool.execute()
    assert res.success is True and res.data["source"] == "default" and res.data["people"] == 0
    assert tool.behaviors.calls == [pytest.approx(math.pi)]
    assert res.message == "Развернулся: людей рядом лидар не видит"


class _SpinBlocked:
    """Поворот, прерванный препятствием (``BehaviorRunner`` кладёт ``blocked``)."""

    def __init__(self):
        self.calls = []

    def spin(self, yaw):
        from rob_box_mcp_tools.base import MCPToolResult

        self.calls.append(yaw)
        data = {"outcome": "aborted", "reason": "aborted", "behavior": "spin", "elapsed_s": 1.0, "blocked": True}
        return MCPToolResult(success=False, error="Nav2 прервал навигацию (ABORTED)", data=data)


@pytest.mark.unit
def test_one_guest_of_two_and_a_bystander_is_not_both_guests(tools):
    # Стенд 19.12.2026 11:06Z, аудитория 101: у следа один гость, второй человек - посторонний в стороне.
    tool = _tool(tools, _scan(people=[(4.4, 4.2), (7.0, 2.9)]), _grid(), trail=math.pi)
    res = tool.execute(turn=False, expected=2)
    assert res.data["people"] == 2 and res.data["group"] == 1
    assert res.message == "Рядом вижу 1 из 2 и ещё 1 в стороне"


@pytest.mark.unit
def test_tool_says_it_is_too_tight_to_turn_and_still_counts(tools):
    # Стенд 19.12.2026 09:10Z: после подъезда к человеку у двери разворот к гостям прерван «Collision Ahead».
    tool = _tool(tools, _scan(people=[(4.3, 4.4), (4.2, 3.5)]), _grid())
    tool.behaviors = _SpinBlocked()
    res = tool.execute(expected=2)
    assert res.success is False and res.data["blocked"] is True and res.data["people"] == 2
    assert res.message == "Не повернулся к людям: тесно, в развороте препятствие; вижу 2 из 2"


@pytest.mark.unit
def test_tool_without_a_map_still_turns_round(tools):
    tool = _tool(tools, _scan(people=[(4.3, 4.4)]), None)
    res = tool.execute()
    assert res.data["lidar"] is False and res.data["source"] == "default"
    assert tool.behaviors.calls == [pytest.approx(math.pi)]


@pytest.mark.unit
def test_count_only_does_not_turn(tools):
    tool = _tool(tools, _scan(people=[(4.3, 4.4), (4.2, 3.5)]), _grid())
    res = tool.execute(turn=False)
    assert res.success is True and tool.behaviors.calls == []
    assert res.data["people"] == 2 and res.message == "Рядом вижу 2"
    assert all(abs(angle) > 150 for angle in res.data["people_deg"])


@pytest.mark.unit
def test_already_facing_the_group_does_not_turn(tools):
    tool = _tool(tools, _scan(people=[(8.0, 4.2), (8.2, 3.6)]), _grid())
    res = tool.execute()
    assert res.success is True and tool.behaviors.calls == [] and res.data["turned_deg"] == 0
    assert res.message.startswith("Уже смотрю на людей")


@pytest.mark.unit
def test_map_message_becomes_a_grid(tools):
    message = types.SimpleNamespace(
        info=types.SimpleNamespace(
            resolution=0.05, width=3, height=2, origin=types.SimpleNamespace(position=types.SimpleNamespace(x=-1.0, y=2.0))
        ),
        data=[0, 100, -1, 0, 0, 0],
    )
    grid = tools.face_group.grid_from_message(message)
    assert (grid.resolution, grid.origin_x, grid.origin_y, grid.width, grid.height) == (0.05, -1.0, 2.0, 3, 2)
    assert grid.value(-0.96, 2.01) == 0 and grid.value(-0.91, 2.01) == 100 and grid.value(5.0, 5.0) == -1


@pytest.mark.unit
def test_tool_turns_to_the_guests_that_followed_not_to_the_students(tools):
    # Робот курсом на +Y (как у двери аудитории), след позади-слева: приехал с -X.
    scan = _scan(people=GUESTS + STUDENTS, yaw=math.pi / 2)
    tool = _tool(tools, scan, _grid(), yaw=math.pi / 2, trail=math.pi / 2)
    res = tool.execute()
    (yaw,) = tool.behaviors.calls
    assert yaw == pytest.approx(math.pi / 2, abs=math.radians(12))  # к гостям на -X: налево на 90°
    assert res.data["people"] == 5 and res.data["group"] == 2 and res.data["trail_deg"] == 90
    assert sorted(res.data["group_deg"]) == [pytest.approx(83, abs=4), pytest.approx(98, abs=4)]
    assert "налево" in res.message and res.message.endswith("вижу 2 и ещё 3 в стороне")


@pytest.mark.unit
def test_tool_counts_the_group_without_turning(tools):
    tool = _tool(tools, _scan(people=GUESTS + STUDENTS), _grid(), trail=math.pi)
    res = tool.execute(turn=False, expected=2)
    # Стенд 19.12.2026 11:06Z: «вижу 2, в группе 1 из 2» модель прочла как «оба на месте» - первыми гости.
    assert tool.behaviors.calls == [] and res.message == "Рядом вижу 2 из 2 и ещё 3 в стороне"


def _odom(x, y, yaw=0.0, covariance=0.01):
    position = types.SimpleNamespace(x=x, y=y, z=0.0)
    orientation = types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    return types.SimpleNamespace(
        pose=types.SimpleNamespace(
            covariance=[covariance] + [0.0] * 35, pose=types.SimpleNamespace(position=position, orientation=orientation)
        )
    )


@pytest.mark.unit
def test_odom_trail_points_back_the_way_the_robot_came(tools):
    trail = tools.face_group.OdomTrail()
    assert trail.relative() is None
    for step in range(31):
        trail.on_odom(_odom(0.1 * step, 0.0))  # проехал 3 м по +X
    assert trail.relative() == pytest.approx(math.pi, abs=0.01)  # след позади
    trail.on_odom(_odom(3.0, 0.0, yaw=math.pi / 2))  # развернулся налево на месте
    assert trail.relative() == pytest.approx(math.pi / 2, abs=0.01)  # след теперь слева
    trail.on_odom(_odom(0.0, 0.0, covariance=9999.0))  # кадр без лидарной привязки не пишется
    assert trail.relative() == pytest.approx(math.pi / 2, abs=0.01)
    trail.on_odom(_odom(9.0, 0.0))  # скачок одометрии - след заново
    assert trail.relative() is None


@pytest.mark.unit
def test_odom_trail_listens_through_the_server_telemetry_feed(tools):
    """#6604: след слушает /odom через подачу телеметрии сервера - не в его исполнителе."""
    from rob_box_mcp_tools import telemetry_feed

    feed_node = MagicMock()
    server = MagicMock()
    server.telemetry_feed = telemetry_feed.TelemetryFeed(feed_node, MagicMock())
    trail = tools.face_group.OdomTrail(server)

    server.create_subscription.assert_not_called()
    (_msg_type, topic, deliver, _qos), _kwargs = feed_node.create_subscription.call_args
    assert topic == tools.face_group.TRAIL_TOPIC == "/odom"
    for step in range(31):
        deliver(_odom(0.1 * step, 0.0))
    assert trail.relative() == pytest.approx(math.pi, abs=0.01)


@pytest.mark.unit
def test_odom_trail_goes_stale_while_the_robot_stands(tools):
    # Стенд №93: экскурсия началась там, где робот простоял после прошлой пробы, - старый след не «шли следом».
    now = [100.0]
    trail = tools.face_group.OdomTrail(clock=lambda: now[0])
    for step in range(31):
        trail.on_odom(_odom(0.1 * step, 0.0))
    assert trail.relative() == pytest.approx(math.pi, abs=0.01)
    now[0] += tools.face_group.TRAIL_FRESH_S + 1  # простоял больше минуты
    trail.on_odom(_odom(3.0, 0.0, yaw=math.pi / 2))  # разворот на месте - не езда
    assert trail.relative() is None
    for step in range(1, 21):
        trail.on_odom(_odom(3.0, 0.1 * step, yaw=math.pi / 2))  # поехал дальше - след снова свежий
    assert abs(trail.relative()) == pytest.approx(math.pi, abs=0.01)  # позади


@pytest.mark.unit
def test_catalog_shape_and_open_with_the_core(tools):
    """Ядро знает тул с 0.7.169 (класс, владелец, фразы, срез экскурсии и хода остановки) - тул открыт личности."""
    tool = _tool(tools, None, None)
    assert tool.name == "face_group" and tool.llm_visible is True and tool.slice == "personality"
    assert [p.name for p in tool.parameters] == ["expected", "turn"]
