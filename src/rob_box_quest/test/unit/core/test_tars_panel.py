"""Тесты core.tars_panel: ответ супервизора с рядами точек → событие ``tars_panel_data`` для шлема (ADR-0085)."""

from __future__ import annotations

import json

import pytest

from rob_box_quest.core.tars_panel import panel_event

_ANSWER = {
    "request_id": "req1",
    "status": "ok",
    "datasource": "prometheus",
    "query": "100 * sum by (host) (…)",
    "title": "загрузка процессоров плат, проценты",
    "note": "",
    "summary": "Вывел на TARS 2: загрузка процессоров плат, проценты — Main Pi: 39.40",
    "series": [
        {"name": "Main Pi", "labels": {"host": "main-pi"}, "points": [[1788893900.0, 38.1], [1788893960.0, 39.4]]},
    ],
    "lines": [],
    "available": [],
    "range_minutes": 15,
    "url": "http://192.168.2.122:3000/explore?orgId=1",
    "error": "",
}


def _event(**changes):
    return panel_event(json.dumps({**_ANSWER, **changes}, ensure_ascii=False), now=1788893961.5)


def test_answer_becomes_the_event_of_the_panel() -> None:
    event = _event()
    assert (event["type"], event["ts_ms"]) == ("tars_panel_data", 1788893961500)
    for key in ("request_id", "status", "datasource", "query", "title", "summary", "series", "url"):
        assert event[key] == _ANSWER[key]


def test_no_data_comes_with_what_can_be_asked() -> None:
    """Пустой ответ - тоже событие, со словарём: раньше узел его терял, и «Есть, например…» шлем не показывал."""
    event = _event(status="empty", series=[], available=["cpu — загрузка процессоров плат"])
    assert (event["status"], event["series"]) == ("empty", [])
    assert event["available"] == ["cpu — загрузка процессоров плат"]


def test_lists_of_a_foreign_publisher_are_cut() -> None:
    event = _event(series=[{"name": str(n), "points": []} for n in range(30)], lines=["x"] * 90, available="cpu")
    assert (len(event["series"]), len(event["lines"]), event["available"]) == (8, 40, [])


@pytest.mark.parametrize("raw", ["not-json", "[1, 2]", "", None])
def test_foreign_message_gives_no_event(raw) -> None:
    assert panel_event(raw) is None
