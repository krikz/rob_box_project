"""#6158: тул ``observe`` - «понаблюдай»: просит узел наблюдения на Vision и ждёт итог по ``request_id``.

Контракт:
  1. Запрос - JSON ``{request_id, question, ids, who, seconds}`` в ``/perception/observe/request``; ``who`` - имя
     знакомого → id записей лиц (служба ``/perception/people``), неизвестное имя - отказ до запроса.
  2. Итог узла - по своему ``request_id``; чужие итоги не путаются; нет итога за окно + запас - ``no_answer``.
  3. Успех - ``answer`` (yes/no/unclear), ``evidence``, ``at_s``, ``video`` в данных; отказ узла - его ``reason``.
  4. Окно - в пределах 10-90 с; пустой вопрос - отказ.
"""

import importlib.util
import sys
import threading
import types
from pathlib import Path
from unittest.mock import MagicMock

import pytest

_PKG = Path(__file__).resolve().parents[2] / "rob_box_mcp_tools"


@pytest.fixture
def observe(monkeypatch):
    for name in ("rclpy", "rclpy.action", "std_msgs", "std_msgs.msg"):
        monkeypatch.setitem(sys.modules, name, MagicMock())
    tools_pkg = types.ModuleType("rob_box_mcp_tools.tools")
    tools_pkg.__path__ = [str(_PKG / "tools")]
    monkeypatch.setitem(sys.modules, "rob_box_mcp_tools.tools", tools_pkg)
    modules = {}
    for short in ("people", "observe"):
        full = f"rob_box_mcp_tools.tools.{short}"
        monkeypatch.delitem(sys.modules, full, raising=False)
        spec = importlib.util.spec_from_file_location(full, _PKG / "tools" / f"{short}.py")
        module = importlib.util.module_from_spec(spec)
        monkeypatch.setitem(sys.modules, full, module)
        spec.loader.exec_module(module)
        modules[short] = module
    monkeypatch.setattr(modules["observe"], "RESULT_SLACK_S", 0.2)
    return modules["observe"]


_PEOPLE = {"people": [
    {"id": "aaaa1111", "name": "Марио"},
    {"id": "bbbb2222", "name": None, "epithet": "Седой усач"},
]}


def _people(ok=True):
    def call(op, flt, person_id, name):
        return ok, "" if ok else "owner_unavailable", _PEOPLE

    return call


class _Vision:
    """Фейк узла наблюдения: на запрос отвечает итогом (или молчит), записывает запросы."""

    def __init__(self, reply=None, delay=0.0, stray=False):
        self.requests = []
        self.reply, self.delay, self.stray = reply, delay, stray
        self.tool = None

    def __call__(self, request):
        self.requests.append(request)
        if self.reply is None:
            return

        def answer():
            if self.stray:
                self.tool._box.deliver({"request_id": "observe-чужой", "ok": True, "answer": "yes"})
            self.tool._box.deliver({"request_id": request["request_id"], **self.reply})

        threading.Timer(self.delay, answer).start()


def _tool(module, vision, people=None):
    tool = module.ObserveTool(MagicMock(), people_call=people or _people(), publish=vision)
    vision.tool = tool
    return tool


@pytest.mark.unit
def test_yes_with_evidence_and_video(observe):
    vision = _Vision({"ok": True, "answer": "yes", "evidence": "подносит сигарету ко рту", "at_s": 17.0,
                      "frames": 24, "batches": 2, "video": "/data/observations/x/video.mp4"}, stray=True)
    res = _tool(observe, vision).execute("Курит ли человек?", who="Марио", seconds=10)
    assert res.success is True and res.data["answer"] == "yes" and res.data["at_s"] == 17.0
    assert res.data["video"].endswith("video.mp4") and res.data["who"] == "Марио"
    assert res.message == "Да: подносит сигарету ко рту"
    (request,) = vision.requests
    assert request["ids"] == ["aaaa1111"] and request["question"] == "Курит ли человек?" and request["seconds"] == 10


@pytest.mark.unit
def test_watched_person_is_named_by_the_face_of_the_target(observe):
    """Стенд 18.12 04:15Z: доклад «лицо есть в базе, но без имени». Узел отдаёт ``face_id`` цели - тул называет её."""
    vision = _Vision({"ok": True, "answer": "yes", "evidence": "сигарета и дым.", "face_id": "aaaa1111ffff0000",
                      "face_samples": 7})
    res = _tool(observe, vision).execute("Курит ли человек?")
    assert res.success is True and res.data["face_id"] == "aaaa1111ffff0000" and res.data["face_samples"] == 7
    assert res.data["person_id"] == "aaaa1111" and res.data["person_name"] == "Марио"
    assert "about_only" not in res.data
    assert res.message == "Да: сигарета и дым. Наблюдал за: Марио", "точка модели не удваивается (стенд 05:45Z)"


@pytest.mark.unit
def test_watched_person_without_a_name_is_not_called_by_the_nickname(observe):
    """#3781: робот смотрит на него в упор и отвечает при нём. Кличка - в данных для рассказа другим, не в итоге."""
    vision = _Vision({"ok": True, "answer": "yes", "evidence": "сигарета и дым.", "face_id": "bbbb2222ffff0000"})
    res = _tool(observe, vision).execute("Курит ли человек?")
    assert res.data["person_id"] == "bbbb2222" and res.data["person_name"] is None
    assert res.data["about_only"] == {"nickname": "Седой усач"}
    assert res.message == "Да: сигарета и дым."


@pytest.mark.unit
def test_unknown_face_or_silent_people_keep_the_plain_result(observe):
    vision = _Vision({"ok": True, "answer": "no", "evidence": "работает ключом", "face_id": "ffff9999"})
    res = _tool(observe, vision).execute("Курит ли человек?")
    assert res.success is True and "person_id" not in res.data and res.message == "Нет: работает ключом"
    vision = _Vision({"ok": True, "answer": "no", "evidence": "работает ключом", "face_id": "aaaa1111ffff"})
    res = _tool(observe, vision, people=_people(ok=False)).execute("Курит ли человек?")
    assert res.success is True and "person_id" not in res.data


@pytest.mark.unit
def test_anyone_by_epithet_and_without_name(observe):
    vision = _Vision({"ok": True, "answer": "no", "evidence": "работает ключом"})
    tool = _tool(observe, vision)
    known = tool.execute("Курит ли?", who="Седого усача").data
    assert vision.requests[0]["ids"] == ["bbbb2222"] and vision.requests[0]["who"] == "Седой усач"
    assert known["answer"] == "no" and known["who"] is None and known["about_only"] == {"nickname": "Седой усач"}
    anyone = tool.execute("Курит ли?")
    assert anyone.success and vision.requests[1]["ids"] == []
    assert anyone.data["who"] is None and "about_only" not in anyone.data


@pytest.mark.unit
@pytest.mark.parametrize("said, who", [("Усача", "bbbb2222"), ("дядю Марио", "aaaa1111")])
def test_he_is_called_as_people_do(observe, said, who):
    """Как зовут людей, а не точки карты (``people.person_named``): часть клички, «дядя»."""
    vision = _Vision({"ok": True, "answer": "no", "evidence": "работает ключом"})
    assert _tool(observe, vision).execute("Курит ли?", who=said).success and vision.requests[0]["ids"] == [who]


@pytest.mark.unit
def test_unknown_name_and_silent_people_refuse_before_watching(observe):
    vision = _Vision({"ok": True, "answer": "no"})
    res = _tool(observe, vision).execute("Курит ли?", who="Вася")
    assert res.success is False and res.data["reason"] == observe.REASON_UNKNOWN_NAME and vision.requests == []
    res = _tool(observe, vision, people=_people(ok=False)).execute("Курит ли?", who="Марио")
    assert res.data["reason"] == observe.REASON_PEOPLE_UNAVAILABLE and vision.requests == []


@pytest.mark.unit
def test_vision_refusal_keeps_its_reason(observe):
    vision = _Vision({"ok": False, "reason": "camera_silent"})
    res = _tool(observe, vision).execute("Курит ли?")
    assert res.success is False and res.data["reason"] == "camera_silent"


@pytest.mark.unit
def test_silence_is_no_answer(observe, monkeypatch):
    monkeypatch.setattr(observe, "SECONDS_RANGE", (0.0, 90.0))
    vision = _Vision(None)
    res = _tool(observe, vision).execute("Курит ли?", seconds=0.1)
    assert res.success is False and res.data["reason"] == observe.REASON_NO_ANSWER


@pytest.mark.unit
@pytest.mark.parametrize("given, used", [(None, 45.0), ("x", 45.0), (3, 10.0), (60, 60.0), (500, 90.0)])
def test_seconds_are_clamped(observe, given, used):
    assert observe.clamp_seconds(given) == used


@pytest.mark.unit
def test_empty_question_is_refused(observe):
    vision = _Vision({"ok": True, "answer": "no"})
    res = _tool(observe, vision).execute("  ")
    assert res.success is False and vision.requests == []


@pytest.mark.unit
def test_tool_contract(observe):
    tool = _tool(observe, _Vision(None))
    assert tool.name == "observe" and tool.slice == "personality"
    assert tool.llm_visible is True, "ядро 0.7.133 знает observe - личности виден"
    params = {p.name: p for p in tool.parameters}
    assert set(params) == {"question", "who", "seconds"} and params["question"].required
    assert (params["seconds"].default, params["seconds"].minimum, params["seconds"].maximum) == (45.0, 10.0, 90.0)
