"""Поздний итог действия закрывает его в событиях хода (rob_box_project#5895, просьба экрана мостика 15.12.2026 20:11Z).

Лента «что в голове у робота» видела у поездки одно событие ``action`` - ``pending`` (обещание «Еду к точке …»): поздний
итог («Приехал…», вытеснена новой целью, погашена своим стопом) уходил только речью или в журнал хода, и экран держал
поездку «ИСПОЛНЯЕТСЯ» после приезда или стопа. Теперь :func:`turn.note_late` (хосты зовут его из ``on_late`` и
``on_quiet``) пишет журнал хода и шлёт ``action`` с итогом тем же ходом - звучит фраза итога или нет.
"""

from types import MappingProxyType

from rob_box_dialog import knowledge as kn
from rob_box_dialog.e2e_events import KINDS
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session
from rob_box_dialog.turn import TurnEngine, note_late
from stop_stand import Ports  # noqa: E402 — стенд рядом


class Events:
    """Писатель событий хода: копит (вид, ход, данные)."""

    def __init__(self):
        self.rows = []

    def write(self, kind, *, turn_id, epoch, agent, text="", data=None):
        assert kind in KINDS, f"вид {kind!r} неизвестен e2e-БД"
        self.rows.append((kind, turn_id, dict(data or {})))

    def actions(self):
        return [(turn_id, data) for kind, turn_id, data in self.rows if kind == "action"]


def _engine(events):
    return TurnEngine(Session("personality"), Ports([]), system_prompt="Ты робот.", events=events)


def _late(status, reason=None, tool="navigate_to_waypoint", cls="action.motion", turn_id="t7/0", data=None):
    return ActionResult(turn_id, 0, "personality", tool, cls, status, reason=reason, data=MappingProxyType(dict(data or {})))


def test_arrival_closes_the_trip_with_its_turn():
    events = Events()
    note_late(_engine(events), _late("done"))
    expected = {"tool": "navigate_to_waypoint", "status": "done", "reason": None, "cls": "action.motion", "late": True}
    assert events.actions() == [("t7", expected)]


def test_a_trip_replaced_by_a_new_goal_is_closed_though_nothing_is_said():
    """Вытесненная новой целью поездка молчит (``NAV_PREEMPTED``), но событие итога уходит."""
    events = Events()
    note_late(_engine(events), _late("cancelled", kn.NAV_PREEMPTED))
    [(turn_id, data)] = events.actions()
    assert turn_id == "t7" and data["status"] == "cancelled" and data["reason"] == kn.NAV_PREEMPTED


def test_a_trip_stopped_by_its_own_stop_is_closed_on_the_quiet_path_too():
    """``on_quiet`` (поездку погасил свой стоп): слов нет, журнал и событие - есть."""
    events = Events()
    note_late(_engine(events), _late("cancelled", data={kn.NAV_OUTCOME_FIELD: kn.NAV_CANCELED}))
    [(_turn, data)] = events.actions()
    assert data["status"] == "cancelled" and data["late"] is True


def test_the_class_of_the_call_comes_from_its_arguments():
    events = Events()
    note_late(_engine(events), _late("done", tool="music_library", cls="action.media", data={"action": "list"}))
    [(_turn, data)] = events.actions()
    assert data["cls"] == "query"


def test_the_journal_gets_the_late_outcome(monkeypatch):
    engine = _engine(Events())
    seen = []
    monkeypatch.setattr(engine.log, "late", lambda result, phrase_of: seen.append(result.status) or True)
    note_late(engine, _late("done"))
    assert seen == ["done"]


def test_without_an_event_writer_nothing_breaks():
    """Прод без ленты и e2e-БД (писателя нет): журнал хода есть, событий нет, исключений нет."""
    note_late(_engine(None), _late("done"))
