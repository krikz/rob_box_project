"""Скрипт не снимает чужую поездку (``motion_owner``; разбор записи шлема 18.12.2026, bridgeqa).

07:28:11Z владелец голосом начал ``find_person``; 07:28:21.843Z харнесс стенда прислал ``navigate_to_waypoint(холл)`` -
новая цель Nav2 сняла поиск (``preempted``), доклада не было.
"""

from __future__ import annotations

import ast
from pathlib import Path

import pytest

from rob_box_mcp_tools import motion_owner as mo

PKG = Path(__file__).resolve().parents[2] / "rob_box_mcp_tools"
MOTION = {"navigate_to_waypoint", "find_person", "approach_person", "move_direction"}


class _Clock:
    def __init__(self) -> None:
        self.now = 100.0

    def __call__(self) -> float:
        return self.now


def _owner():
    clock = _Clock()
    return mo.MotionOwner(lambda tool: tool in MOTION, clock=clock), clock


def test_script_motion_during_a_voice_trip_is_refused_with_the_reason():
    owner, clock = _owner()
    voice, busy = owner.admit("dialogue_node", "find_person", "b2190621")
    assert voice is not None and busy is None
    clock.now += 10.0
    ticket, busy = owner.admit("harness", "navigate_to_waypoint", "stand-1")
    assert ticket is None
    assert (busy.sender, busy.tool, busy.request_id) == ("dialogue_node", "find_person", "b2190621")
    assert owner.busy_for(busy) == pytest.approx(10.0)
    data = mo.refusal_data(busy, owner.busy_for(busy))
    assert data == {
        "reason": mo.MOTION_BUSY, "busy_tool": "find_person", "busy_sender": "dialogue_node",
        "busy_request_id": "b2190621", "busy_for_s": 10.0,
    }
    message = mo.refusal_message(busy, 10.0)
    assert "find_person" in message and "dialogue_node" in message and mo.TAKEOVER_FIELD in message


def test_explicit_takeover_lets_the_script_through():
    owner, _clock = _owner()
    owner.admit("dialogue_node", "find_person", "voice")
    ticket, busy = owner.admit("harness", "navigate_to_waypoint", "stand", takeover=True)
    assert ticket is not None and busy is None


def test_stop_and_non_motion_tools_always_pass():
    owner, _clock = _owner()
    owner.admit("dialogue_node", "find_person", "voice")
    assert owner.admit("harness", "stop_navigation", "stand-stop") == (None, None)
    assert owner.admit("harness", "speak_text", "stand-say") == (None, None)


def test_a_person_still_replaces_a_script_trip():
    owner, _clock = _owner()
    owner.admit("harness", "navigate_to_waypoint", "stand")
    for sender in ("dialogue_node", "avatar_supervisor", "telegram_agent"):
        ticket, busy = owner.admit(sender, "move_direction", f"{sender}-1")
        assert ticket is not None and busy is None


def test_script_trips_do_not_block_each_other():
    owner, _clock = _owner()
    owner.admit("harness", "navigate_to_waypoint", "stand-1")
    ticket, busy = owner.admit("harness", "approach_person", "stand-2")
    assert ticket is not None and busy is None


def test_a_finished_voice_trip_frees_the_robot():
    owner, _clock = _owner()
    voice, _ = owner.admit("dialogue_node", "find_person", "voice")
    owner.release(voice)
    owner.release(None)
    ticket, busy = owner.admit("harness", "navigate_to_waypoint", "stand")
    assert ticket is not None and busy is None


def test_the_freshest_foreign_trip_is_named():
    owner, clock = _owner()
    owner.admit("telegram_agent", "navigate_to_waypoint", "tg")
    clock.now += 5.0
    owner.admit("dialogue_node", "find_person", "voice")
    _ticket, busy = owner.admit("harness", "move_direction", "stand")
    assert busy.request_id == "voice"


def _nav_goal_tools():
    found = {}
    for path in sorted((PKG / "tools").glob("*.py")):
        for node in ast.parse(path.read_text(encoding="utf-8")).body:
            if not isinstance(node, ast.ClassDef):
                continue
            source = name = None
            for item in node.body:
                if isinstance(item, ast.Assign) and any(getattr(t, "id", "") == "event_source" for t in item.targets):
                    source = getattr(item.value, "value", None)
                if isinstance(item, ast.FunctionDef) and item.name == "name":
                    returns = [s.value.value for s in ast.walk(item) if isinstance(s, ast.Return)
                               and isinstance(s.value, ast.Constant)]
                    name = returns[0] if returns else None
            if name:
                found[name] = source
    return found


def test_motion_is_every_tool_that_sets_a_nav2_goal_and_stop_is_not():
    sources = _nav_goal_tools()
    motion = {name for name, source in sources.items() if source == mo.NAV_ACTION_SOURCE}
    assert {"navigate_to_waypoint", "navigate_to_coordinates", "move_direction", "approach_person", "find_person",
            "follow_person", "follow_object", "go_to_map_item"} <= motion
    assert "stop_navigation" in sources and "stop_navigation" not in motion


def test_run_refuses_without_executing_and_releases_after_any_end():
    owner, _clock = _owner()
    voice, _ = owner.admit("dialogue_node", "find_person", "voice")
    executed = []

    def refuse(message, data):
        return ("refused", data["reason"], message)

    refused = owner.run("harness", "navigate_to_waypoint", "stand", False, lambda: executed.append(1), refuse)
    assert refused[:2] == ("refused", mo.MOTION_BUSY) and executed == []
    owner.release(voice)

    def boom():
        raise RuntimeError("nav2 down")

    with pytest.raises(RuntimeError):
        owner.run("dialogue_node", "find_person", "voice-2", False, boom, refuse)
    assert owner.run("harness", "navigate_to_waypoint", "stand-2", False, lambda: "done", refuse) == "done"


class _Registry:
    def __init__(self, sources):
        self._tools = {name: type("Tool", (), {"event_source": source})() for name, source in sources.items()}

    def get_tool(self, name):
        return self._tools.get(name)


def test_nav_goal_tools_reads_event_source_from_the_registry():
    is_motion = mo.nav_goal_tools(_Registry({
        "navigate_to_waypoint": mo.NAV_ACTION_SOURCE,
        "stop_navigation": "srv:/navigate_to_pose/_action/cancel_goal",
        "speak_text": "/voice/speech/event",
    }))
    assert is_motion("navigate_to_waypoint") is True
    assert not is_motion("stop_navigation") and not is_motion("speak_text") and not is_motion("unknown")
    assert is_motion(None) is False


def _method(name):
    tree = ast.parse((PKG / "mcp_server.py").read_text(encoding="utf-8"))
    server = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "MCPServer")
    return next(n for n in server.body if isinstance(n, ast.FunctionDef) and n.name == name)


def _calls(node, dotted):
    return [c for c in ast.walk(node) if isinstance(c, ast.Call) and ast.unparse(c.func) == dotted]


def test_server_executes_every_tool_through_the_owner_after_the_other_guards():
    handler = _method("on_execute_request")
    (run_call,) = _calls(handler, "self.motion_owner.run")
    (fsm_check,) = _calls(handler, "self.mapping_state.is_tool_allowed")
    assert fsm_check.lineno < run_call.lineno
    lambdas = [arg for arg in run_call.args if isinstance(arg, ast.Lambda)]
    assert len(lambdas) == 1
    body = lambdas[0].body
    assert isinstance(body, ast.Call) and ast.unparse(body.func) == "execute_as"
    assert [ast.unparse(arg) for arg in body.args] == ["self.registry", "sender", "tool_name", "parameters"]
    assert any("motion_owner.TAKEOVER_FIELD" in ast.unparse(arg) for arg in run_call.args)
    assert len(_calls(handler, "execute_as")) == 1
    assert _calls(_method("__init__"), "motion_owner.nav_goal_tools")


def test_the_chat_does_not_pull_the_charging_cable():
    """Кнопка «Найди и пришли фото» нажата издалека, а робот стоит на проводе: поездка - отказ словами, остальное можно. Кто рядом - видит сам."""
    plugged = [True]
    owner = mo.MotionOwner(lambda tool: tool in MOTION, on_cable=lambda: plugged[0])

    def ask(sender, tool):
        return owner.run(sender, tool, "r1", False, lambda: "поехал", lambda message, data: (message, data))

    assert ask("telegram_agent", "navigate_to_waypoint") == (mo.ON_CABLE_SAID, {"reason": mo.ON_CABLE, "summary": mo.ON_CABLE_SAID})
    assert ask("telegram_agent", "stop_navigation") == ask("dialogue_node", "navigate_to_waypoint") == "поехал"
    assert ask("avatar_supervisor", "move_direction") == "поехал", "оператор в шлеме ведёт робота сам"
    plugged[0] = False
    assert ask("telegram_agent", "navigate_to_waypoint") == "поехал"


def test_the_server_tells_the_owner_about_the_cable():
    (built,) = _calls(_method("__init__"), "motion_owner.MotionOwner")
    (cable,) = [word.value for word in built.keywords if word.arg == "on_cable"]
    assert ast.unparse(cable) == "lambda: on_charger(self.battery_tool.volts)", "тот же порог, что у дел на потом"
