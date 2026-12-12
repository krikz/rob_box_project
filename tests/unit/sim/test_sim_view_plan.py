"""Точки обзора для съёмки карты (#4468): видимость, запас корпуса и путь без поворотов в узком месте."""

from __future__ import annotations

import math

import pytest

from rob_box_sim import view_plan as vp

ROOM = (0.0, 0.0, 6.0, 6.0)
START = (3.0, 1.0)


def test_geometry_primitives():
    box = (2.0, 2.0, 4.0, 3.0)
    assert vp.rect_distance((3.0, 2.5), box) == 0.0
    assert vp.rect_distance((5.0, 2.5), box) == pytest.approx(1.0)
    assert vp.rect_distance((5.0, 4.0), box) == pytest.approx(math.sqrt(2.0))
    assert vp.segment_hits((0.0, 2.5), (6.0, 2.5), box)
    assert not vp.segment_hits((0.0, 1.0), (6.0, 1.0), box)
    assert not vp.segment_hits((0.0, 3.5), (1.9, 0.0), box)
    assert vp.clear_of((1.0, 1.0), ROOM, [box]) == pytest.approx(1.0)  # до стены зоны
    assert vp.clear_of((3.0, 1.2), ROOM, [box]) == pytest.approx(0.8)  # до коробки
    assert vp.clear_of((-0.5, 1.0), ROOM, [box]) < 0.0


def test_visible_needs_free_ray_and_range():
    box = [(2.0, 2.0, 4.0, 3.0)]
    assert vp.visible((3.0, 1.0), (3.0, 1.9), box, 8.0)
    assert not vp.visible((3.0, 1.0), (3.0, 4.0), box, 8.0)  # за коробкой
    assert vp.visible((0.5, 1.0), (0.5, 5.0), box, 8.0)  # мимо коробки
    assert not vp.visible((0.5, 1.0), (0.5, 5.0), box, 3.0)  # дальше дальности


def test_empty_room_needs_no_views():
    plan = vp.plan_zone(ROOM, [], [START], START, START)
    assert plan.views == () and plan.vertices == ()
    assert plan.seen_before == plan.seen_after == plan.cells == 24 * 24


def test_box_shadow_is_opened_by_one_view_and_route_returns():
    """Коробка посреди комнаты: с точки у входа не видно за ней; одна точка обзора открывает тень, путь
    возвращается к выходу."""
    box = (2.0, 2.5, 4.0, 3.5)
    plan = vp.plan_zone(ROOM, [box], [START], START, START)
    spec = vp.ViewSpec()
    assert plan.cells - plan.seen_before > 100  # тень за коробкой — десятки клеток
    assert plan.cells - plan.seen_after < spec.min_gain_cells  # остаток меньше, чем стоит отдельной точки
    assert len(plan.views) >= 1 and plan.tight_turns == 0
    assert plan.vertices[-1] == START
    for vertex in plan.vertices:
        assert vp.clear_of(vertex, ROOM, [box]) >= spec.turn_clear_m - 1e-6
    points = [START, *plan.vertices]
    for a, b in zip(points, points[1:]):  # прямые между вершинами не задевают запас пути
        n = max(1, int(math.dist(a, b) / 0.05))
        for k in range(n + 1):
            p = (a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
            assert vp.clear_of(p, ROOM, [box]) >= spec.path_clear_m - spec.line_slack_m - 1e-6


def test_what_is_seen_on_the_way_is_not_revisited():
    """Тень за длинной партой открывается по дороге вдоль неё: отдельной точки обзора посреди прохода нет."""
    desk = (1.5, 2.5, 4.5, 3.1)
    plan = vp.plan_zone(ROOM, [desk], [START], START, START)
    assert plan.cells - plan.seen_after < vp.ViewSpec().min_gain_cells
    assert len(plan.views) == 1  # одна точка за партой; середина прохода видна на ходу


def test_goal_elsewhere_ends_route_there():
    box = (2.0, 2.5, 4.0, 3.5)
    goal = (5.0, 1.0)
    plan = vp.plan_zone(ROOM, [box], [START], START, goal)
    assert plan.vertices[-1] == goal
    off_grid = vp.plan_zone(ROOM, [box], [START], START, (5.1, 1.07))
    assert off_grid.vertices[-1] == (5.1, 1.07)  # выход не на сетке — доезжаем прямой


def test_narrow_passage_is_crossed_straight_without_turning_inside():
    """Проход 1.1 м между коробками: узлы в нём — только пути, без запаса разворота. Маршрут берёт его одной
    прямой, вершин внутри нет."""
    zone = (0.0, 0.0, 8.0, 4.0)
    left, right = (3.5, 0.0, 4.5, 1.45), (3.5, 2.55, 4.5, 4.0)  # проход y 1.45…2.55 на x 3.5…4.5
    start, goal = (1.0, 2.0), (7.0, 2.0)
    plan = vp.plan_zone(zone, [left, right], [start], start, goal)
    assert plan.tight_turns == 0 and plan.vertices[-1] == goal
    for x, y in plan.vertices:
        assert not (3.0 < x < 5.0), (x, y)  # ни одной вершины в проходе и у его краёв


def test_too_narrow_passage_leaves_far_side_unseen_not_invented():
    """Проход 0.8 м: линия хода без запаса 0.5 м не проходит — за стенку не едем, вторая половина видна только
    через щель. План не врёт: seen_after меньше числа клеток."""
    zone = (0.0, 0.0, 8.0, 4.0)
    left, right = (3.9, 0.0, 4.1, 1.6), (3.9, 2.4, 4.1, 4.0)
    start = (1.0, 2.0)
    plan = vp.plan_zone(zone, [left, right], [start], start, start)
    assert all(x < 3.9 for x, _ in plan.vertices)
    assert plan.seen_after < plan.cells


def test_start_without_turn_clearance_is_refused():
    with pytest.raises(ValueError, match="запаса разворота"):
        vp.plan_zone(ROOM, [], [], (0.3, 0.3), (3.0, 3.0))
