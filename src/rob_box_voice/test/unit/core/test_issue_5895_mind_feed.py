"""Лента «что в голове у робота» (#5895): события хода → ``/dialog/mind`` и дальше в e2e-БД, как раньше."""

import json

import pytest

from rob_box_voice.core import mind_feed
from rob_box_voice.core.mind_feed import MindFeed


class Inner:
    """Писатель e2e-БД: копит события, ``close`` помечает."""

    def __init__(self, path="/tmp/e2e.db", fail=False):
        self.path, self.fail, self.rows, self.closed = path, fail, [], False

    def write(self, kind, *, turn_id, epoch, agent, text="", data=None):
        if self.fail:
            raise ValueError("bad kind")
        self.rows.append((kind, turn_id, epoch, agent, text, dict(data or {})))

    def close(self):
        self.closed = True


def feed(inner=None, clock=lambda: 1797353562.5):
    sent = []
    return MindFeed(sent.append, "personality", clock=clock, inner=inner), sent


def test_turn_events_reach_the_topic_with_short_fields_only():
    mind, sent = feed()
    mind.write("user", turn_id="t1", epoch=3, agent="personality", text="робот едь в холл", data={"source": "voice"})
    mind.write("command", turn_id="t1", epoch=3, agent="personality",
               data={"provider": "deepseek", "valid": True, "reason": None, "raw": {"big": "x" * 999}})
    mind.write("action", turn_id="t1", epoch=3, agent="personality",
               data={"tool": "navigate_to_waypoint", "status": "pending", "reason": None, "cls": "action.motion"})
    mind.write("speech_requested", turn_id="t1", epoch=3, agent="personality", text="Еду в холл.",
               data={"speech_id": "sp1", "voice": "", "awaits_start": True})
    mind.write("turn", turn_id="t1", epoch=3, agent="personality",
               data={"stage": "done", "status": "finished", "latency_ms": 1416, "llm_calls": 1, "tokens": 9116,
                     "source": "voice", "secret_internal": [1, 2, 3]})
    got = [json.loads(m) for m in sent]
    assert [g["kind"] for g in got] == ["user", "command", "action", "speech", "turn"]
    assert got[0] == {"v": 1, "t": 1797353562.5, "agent": "personality", "turn": "t1", "kind": "user",
                      "text": "робот едь в холл", "data": {"source": "voice"}}
    assert got[1]["data"] == {"provider": "deepseek", "valid": True, "reason": None}, "внутреннее не уходит"
    assert got[3]["text"] == "Еду в холл." and got[3]["data"] == {"speech_id": "sp1"}
    assert "secret_internal" not in got[4]["data"] and got[4]["data"]["latency_ms"] == 1416


def test_unknown_kind_of_the_core_is_not_published_but_reaches_the_e2e_db():
    inner = Inner()
    mind, sent = feed(inner)
    mind.write("something_new", turn_id="t1", epoch=1, agent="personality")
    assert sent == [] and inner.rows[0][0] == "something_new"


def test_events_still_go_to_the_e2e_db_and_its_refusal_still_raises():
    inner = Inner()
    mind, sent = feed(inner)
    mind.write("user", turn_id="t2", epoch=1, agent="personality", text="привет", data={"source": "voice"})
    assert len(sent) == 1 and inner.rows == [("user", "t2", 1, "personality", "привет", {"source": "voice"})]
    with pytest.raises(ValueError):
        feed(Inner(fail=True))[0].write("user", turn_id="t3", epoch=1, agent="personality")


def test_long_text_is_cut():
    mind, sent = feed()
    mind.write("speech_requested", turn_id="t4", epoch=1, agent="personality", text="а" * 1000)
    assert len(json.loads(sent[0])["text"]) == mind_feed.TEXT_MAX


def test_the_person_of_a_meeting_tool_reaches_the_topic_and_no_name_adds_no_field():
    """Ядро 0.7.153 (``turn.action_data``): у тулов встречи событие ``action`` несёт ``label`` - имя человека, к кому
    робот едет. Лента его пропускает: мостик видит адресата одиночного поиска (стенд №72, 18.12: «▶ find_person» без
    имени). Нет имени у события - нет и поля, как раньше."""
    mind, sent = feed()
    mind.write("action", turn_id="t5", epoch=1, agent="personality",
               data={"tool": "find_person", "status": "pending", "reason": None, "cls": "action.motion",
                     "label": "Пётр Сергеевич"})
    mind.write("action", turn_id="t5", epoch=1, agent="personality",
               data={"tool": "navigate_to_waypoint", "status": "pending", "reason": None, "cls": "action.motion"})
    meeting, trip = (json.loads(message)["data"] for message in sent)
    assert meeting["label"] == "Пётр Сергеевич"
    assert "label" not in trip


def test_heard_but_not_addressed():
    mind, sent = feed()
    mind.heard("ну что там с отчётом", "no_wake")
    got = json.loads(sent[0])
    assert got["kind"] == "heard" and got["turn"] == "" and got["data"] == {"reason": "no_wake"}


def test_broken_publisher_does_not_break_the_turn_and_is_logged_once():
    logs = []

    def broken(_message):
        raise RuntimeError("publisher gone")

    inner = Inner()
    mind = MindFeed(broken, "operator", inner=inner, log=logs.append)
    mind.write("user", turn_id="t5", epoch=1, agent="operator", text="тарс логи")
    mind.write("user", turn_id="t6", epoch=1, agent="operator", text="тарс логи")
    assert len(logs) == 1 and len(inner.rows) == 2


def test_path_and_wrap_and_close_follow_the_e2e_db():
    mind, _sent = feed()
    assert mind.path == "off"
    inner = Inner("/tmp/run.db")
    assert mind.wrap(inner) is mind and mind.path == "/tmp/run.db"
    mind.close()
    assert inner.closed and mind.inner is None and mind.path == "off"
    mind.close()  # повторно - тихо


def test_agent_of_the_event_wins_over_the_feed_default_and_operator_is_tars():
    """Экран мостика красит по двум подписям: ``personality`` и ``tars`` (агент ядра ``operator``)."""
    mind, sent = feed()
    mind.write("user", turn_id="t7", epoch=1, agent="operator", text="тарс")
    mind.write("user", turn_id="t8", epoch=1, agent="", text="тарс")
    assert [json.loads(m)["agent"] for m in sent] == ["tars", "personality"]
    tars = MindFeed([].append, "operator")
    assert json.loads(mind_feed.event("heard", "", "operator", "x", {}, 1.0))["agent"] == "tars"
    assert tars.path == "off"


@pytest.mark.parametrize("core_status, shown", [("pending", "start"), ("done", "ok"), ("rejected", "rejected"),
                                                ("failed", "error"), ("timeout", "error"), ("weird", "error")])
def test_action_status_is_one_of_four(core_status, shown):
    mind, sent = feed()
    mind.write("action", turn_id="t9", epoch=1, agent="personality", data={"tool": "say", "status": core_status})
    assert json.loads(sent[0])["data"]["status"] == shown


def test_kinds_are_the_documented_ones():
    assert mind_feed.kinds() == ("heard", "user", "command", "action", "speech", "turn", "chain")
    assert set(mind_feed.KIND.values()) | {"heard"} == set(mind_feed.FIELDS) == set(mind_feed.kinds())


def test_command_tools_and_chain_events_keep_lists_of_short_names():
    """Ядро 0.7.77: ``command.data.tools`` и вид ``chain`` (план, шаг, итог) - списки имён, без аргументов."""
    mind, sent = feed()
    mind.write("command", turn_id="t10", epoch=1, agent="personality",
               data={"valid": True, "reason": None, "provider": "deepseek", "tools": ["navigate_to_waypoint"] * 20})
    mind.write("chain", turn_id="t10", epoch=1, agent="personality", text="Еду: столовая, аудитория 101, холл.",
               data={"phase": "plan", "task": "route", "steps": ["столовая", "аудитория 101", "холл"]})
    mind.write("chain", turn_id="t10", epoch=1, agent="personality",
               data={"phase": "step", "n": 1, "tool": "navigate_to_waypoint", "place": "столовая", "status": "done"})
    mind.write("chain", turn_id="t10", epoch=1, agent="personality", text="Готово. Доехал: холл.",
               data={"phase": "end", "statuses": ["done", "done", "done"], "stopped": False, "timed_out": False})
    got = [json.loads(m) for m in sent]
    assert len(got[0]["data"]["tools"]) == mind_feed.LIST_MAX
    assert [g["kind"] for g in got[1:]] == ["chain"] * 3
    assert got[1]["data"] == {"phase": "plan", "task": "route", "steps": ["столовая", "аудитория 101", "холл"]}
    assert got[2]["data"]["n"] == 1 and got[2]["data"]["status"] == "done", "статус шага - как у ядра"
    assert got[3]["data"]["stopped"] is False and got[3]["text"] == "Готово. Доехал: холл."


def test_route_goal_and_handover_reach_the_topic_as_an_object():
    """Цель маршрута (#6270, ядро 0.7.163-0.7.165): ``goal`` в плане, счёте (фаза ``goal``) и итоге, ``handed`` у
    вереницы, что отдала цель ходу «куда ещё». Раньше белый список ``chain`` их не знал - мостик не видел ни цели, ни
    счёта; а объект через ``_short`` ушёл бы строкой ``"{'kind': ...}"``."""
    mind, sent = feed()
    goal = {"kind": "sell", "target": 3, "item": "газета"}
    mind.write("chain", turn_id="t11", epoch=1, agent="personality", text="Пошёл продавать газеты.",
               data={"phase": "plan", "task": "route", "steps": ["столовая", "холл"], "goal": goal})
    mind.write("chain", turn_id="t11", epoch=1, agent="personality",
               data={"phase": "goal", "goal": {**goal, "done": 1}})
    mind.write("chain", turn_id="t11", epoch=1, agent="personality",
               data={"phase": "step", "n": 2, "tool": "navigate_to_waypoint", "place": "холл", "status": "goal_more"})
    mind.write("chain", turn_id="t11", epoch=1, agent="personality",
               data={"phase": "end", "statuses": ["done"], "stopped": False, "timed_out": False, "handed": True,
                     "goal": {**goal, "done": 1, "item": "г" * 100, "secret": {"deep": [1, 2]}}})
    plan, count, back, end = (json.loads(message)["data"] for message in sent)
    assert plan["goal"] == goal
    assert count == {"phase": "goal", "goal": {**goal, "done": 1}}
    assert back["status"] == "goal_more"
    assert end["handed"] is True and end["goal"]["done"] == 1
    assert end["goal"]["item"] == "г" * mind_feed.ITEM_MAX, "строка поля объекта - короткая"
    assert end["goal"]["secret"] == str({"deep": [1, 2]})[:mind_feed.ITEM_MAX], "вложенное - строкой, не деревом"


def test_the_guest_count_of_the_turn_to_people_reaches_the_topic():
    """Ядро 0.7.183 (#6270 шаг 3, экскурсия): у итога ``face_group`` - ``group`` {seen, expected}: мостик пишет
    «поворот к людям - 1 из 2». Объект уходит объектом коротких полей, а не строкой."""
    mind, sent = feed()
    mind.write("action", turn_id="t12", epoch=1, agent="personality",
               data={"tool": "face_group", "status": "done", "cls": "action.motion",
                     "group": {"seen": 1, "expected": 2}})
    mind.write("action", turn_id="t12", epoch=1, agent="personality",
               data={"tool": "face_group", "status": "done", "cls": "action.motion",
                     "group": {"seen": 2, "expected": None}})
    counted, alone = (json.loads(message)["data"] for message in sent)
    assert counted["group"] == {"seen": 1, "expected": 2} and counted["status"] == "ok"
    assert alone["group"] == {"seen": 2, "expected": None}


def test_the_kind_of_a_performance_reaches_the_topic_and_a_plain_command_adds_no_field():
    """Ядро 0.7.187: у ``command`` - ``perform`` (``song | rap | tale | poem``), вид выступления команды. Без него
    мостик писал «ДЕЛАЕТ: без действий», пока робот пел (осмотр мостика 19.12.2026). Нет выступления - нет поля."""
    mind, sent = feed()
    mind.write("command", turn_id="t13", epoch=1, agent="personality",
               data={"provider": "deepseek", "valid": True, "reason": None, "tools": [], "perform": "song"})
    mind.write("command", turn_id="t14", epoch=1, agent="personality",
               data={"provider": "deepseek", "valid": True, "reason": None, "tools": ["say_aloud"]})
    song, plain = (json.loads(message)["data"] for message in sent)
    assert song["perform"] == "song" and song["tools"] == []
    assert "perform" not in plain
