"""Эквалайзер под готовой записью (rob_box_project#6949): «добавь баса» — ручкой пульта, песня та же.

Запись по рецепту не пересобрать, как живой трек: раньше «добавь баса» под ней был отказ. Теперь крутятся полки низа и
верха мастер-шины (``masterfilter.scd``), и робот говорит «добавил» только после ответа сервера. Настоящие тулы, дека
и адаптер на симуляторе клока; звук полок меряет scsynth NRT (цифры — в PR).
"""

import struct

import pytest

from rob_box_mcp_tools.engine import master_gain as mg
from rob_box_mcp_tools.engine import record_eq as eq
from rob_box_mcp_tools.engine.record_eq import RecordEq
from rob_box_mcp_tools.engine.renardo_adapter import MASTER_NODE
from rob_box_music import knowledge as kn
from rob_box_music.track_edit import EditPlan, edit_text

from .test_engine_session import _started
from .test_render_mode_6949 import READY, _build_in_place, _hear, _next, _side, _snap, _start
from .test_set_break_6949 import LIVE_SET, RECORDS, _files_sound, _order, _record, _show

pytestmark = pytest.mark.unit

__all__ = ["_build_in_place", "_files_sound"]


class Desk:
    """Мастер-шина: что поставили и держит ли она это (``GainOutcome`` сервера)."""

    def __init__(self):
        self.turns, self.answer = [], mg.GainOutcome(mg.APPLIED, 0.0)

    def __call__(self, knobs):
        self.turns.append(dict(knobs))
        return self.answer


def _studio(tmp_path, order=RECORDS, at=1, **studio):
    rig = _show(tmp_path, order, at=at, **studio)
    rig.desk = Desk()
    rig.dj.editor.eq = RecordEq(rig.desk)
    rig.adapter.eq = rig.dj.editor.eq.of
    return rig


def _edit(rig, words):
    return rig.edit.execute(heard_text=words)


def _knobs(rig):
    """Ручки, с которыми встал последний трек: ``/n_set 999`` на его старте."""
    args = [args for args in rig.sent if args[:2] == ("/n_set", MASTER_NODE)][-1]
    controls = dict(zip(args[2::2], args[3::2]))
    return controls["low"], controls["high"]


# --- правка записи ---------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("words,knobs,said", [
    ("Робот, добавь баса", (4.0, 0.0), "Добавил баса."),
    ("убавь бас", (-4.0, 0.0), None),
    ("убери бас", (eq.KILL_DB, 0.0), "Убрал бас."),
    ("сделай музыку потемнее", (0.0, -5.0), "Сделал звук мрачнее."),
    ("сделай музыку посветлее", (0.0, 4.0), "Сделал звук светлее."),
])
def test_a_record_is_turned_and_not_replaced(tmp_path, words, knobs, said):
    """Трек тот же, нового заказа нет, ручка встала — и фраза та же, что у живого трека."""
    rig = _studio(tmp_path)
    track = rig.owner.now_playing()["track_id"]
    result = _edit(rig, words)
    assert result.success, result
    assert rig.desk.turns == [{"low": knobs[0], "high": knobs[1]}] and result.data["heard"] is True
    assert said is None or result.data["message"] == said
    assert rig.owner.now_playing()["track_id"] == track and len(_started(rig)) == 1


def test_steps_add_up_to_the_limit_and_come_back(tmp_path):
    rig = _studio(tmp_path)
    assert [_edit(rig, "добавь баса").data["message"] for _ in range(3)] == [
        "Добавил баса.", "Добавил баса.", edit_text(EditPlan((), limited=("more_bass",)))]
    assert rig.desk.turns[-1]["low"] == eq.RANGE["low"][1] and len(rig.desk.turns) == 2  # на пределе — не крутим
    _edit(rig, "убери бас")
    assert _edit(rig, "верни бас").data["message"] == "Вернул бас." and rig.desk.turns[-1]["low"] == 0.0
    _edit(rig, "сделай музыку потемнее")
    assert _edit(rig, "верни всё").success and rig.desk.turns[-1] == dict(eq.FLAT)


def test_a_step_from_the_killed_bass_returns_to_the_range():
    assert eq.turned({"low": eq.KILL_DB, "high": 0.0}, eq.TURNS["more_bass"])["low"] == eq.RANGE["low"][0]


@pytest.mark.parametrize("words", ["ускорь", "убери барабаны", "оставь одну мелодию"])
def test_what_a_record_can_not_do_is_said_honestly(tmp_path, words):
    rig = _studio(tmp_path)
    result = _edit(rig, words)
    assert not result.success and result.data["reason"] == "edit_file" and not rig.desk.turns
    assert result.data["message"] == f"{eq.BEYOND_TEXT} {eq.LIVE_TEXT} {eq.CAN_TEXT}"


def test_an_unclear_ask_names_what_a_record_can(tmp_path):
    """Слов правки код не узнал, и модель вид не назвала — перечисляем возможное для записи, а не для живого трека."""
    rig = _studio(tmp_path)
    result = _edit(rig, "сделай как-нибудь по-другому")
    assert not result.success and result.data["message"] == f"{eq.UNKNOWN_TEXT} {eq.CAN_TEXT}"
    assert rig.edit.execute(change="brighter", heard_text="что-то глуховато").data["changes"] == ["brighter"]


def test_going_on_in_the_same_spirit_is_not_a_refusal(tmp_path):
    rig = _studio(tmp_path)
    result = _edit(rig, "продолжай играть эту музыку")
    assert result.success and result.data["kept"] == ["develop"] and not rig.desk.turns
    assert eq.CAN_TEXT not in result.data["message"]


def test_a_double_ask_is_done_by_half_and_says_so(tmp_path):
    rig = _studio(tmp_path)
    result = _edit(rig, "добавь баса и ускорь")
    assert result.success and result.data["changes"] == ["more_bass"] and result.data["missing"] == ["faster"]
    assert result.data["message"] == f"Добавил баса. {eq.BEYOND_TEXT} {eq.LIVE_TEXT}" and not result.data["heard"]


@pytest.mark.parametrize("outcome", [
    mg.GainOutcome(mg.TIMEOUT, 4.0, reason=mg.TIMEOUT),
    mg.GainOutcome(mg.REJECTED, 4.0, confirmed=0.0, reason=mg.MISMATCH),  # образ без ручки держит 0
])
def test_added_is_said_only_after_the_server_agrees(tmp_path, outcome):
    rig = _studio(tmp_path)
    rig.desk.answer = outcome
    result = _edit(rig, "добавь баса")
    assert not result.success and result.data["changes"] == []
    assert result.data["message"] == kn.EDIT_REFUSALS["failed"] and rig.dj.editor.eq.of(_snap(rig, "track_id")[0]) == {}


# --- чьи ручки -------------------------------------------------------------------------------------------------------


def test_the_set_keeps_its_knobs_and_the_ordered_song_has_its_own(tmp_path):
    """Ручки сета — и у следующих его записей; отдельный заказ начинает с ровных, а сет после него — со своих."""
    rig = _studio(tmp_path)
    _edit(rig, "добавь баса")
    _next(rig)
    assert _knobs(rig) == (4.0, 0.0)
    song, _said = _order(rig)
    assert _knobs(rig) == (0.0, 0.0)
    assert _edit(rig, "сделай музыку потемнее").data["message"] == "Сделал звук мрачнее."  # пьеса по нотам — тоже звук
    assert rig.desk.turns[-1] == {"low": 0.0, "high": -5.0}
    _next(rig)
    assert _side(rig) == READY and _knobs(rig) == (4.0, 0.0) and song["track_id"] != _snap(rig, "track_id")[0]


def test_a_single_record_and_a_new_one(tmp_path):
    rig = _studio(tmp_path)
    rig.dj.close_set("user_stop")
    rig.owner.stop("user_stop")
    _record(rig, "Запись 3")
    result = _edit(rig, "убери барабаны")
    assert eq.LIVE_TEXT not in result.data["message"]  # сета нет — «дальше вживую» не о чем
    assert _edit(rig, "добавь баса").success
    rig.clock.run_until(rig.clock.beat + 8)
    _start(rig, RECORDS)
    assert _knobs(rig) == (0.0, 0.0)


def test_a_live_track_is_still_rebuilt_and_the_mood_still_changes_the_set(tmp_path):
    """Живой трек правит рецепт, а не эквалайзер; «помягче» под сетом из записей меняет его стиль (#4173)."""
    rig = _studio(tmp_path, LIVE_SET)
    assert _edit(rig, "добавь баса").data["message"] == "Добавил баса." and not rig.desk.turns
    _hear(rig, "верни готовые")
    _next(rig)
    assert _side(rig) == READY and _edit(rig, "добавь баса").success and rig.desk.turns == [{"low": 4.0, "high": 0.0}]
    softer = _edit(rig, "сделай музыку помягче")
    assert softer.data["set_style"] == kn.SET_VIBES["softer"].style and len(rig.desk.turns) == 1


def test_without_the_desk_the_refusal_is_as_it_was(tmp_path):
    rig = _show(tmp_path, at=1)
    result = _edit(rig, "добавь баса")
    assert not result.success and result.data["message"] == kn.EDIT_REFUSALS["set"]


# --- подтверждение сервера -------------------------------------------------------------------------------------------


def _reply(node, knob, value):
    """Пакет ``/n_set <node> <knob> <value>`` — ответ scsynth на ``/s_get``."""
    def padded(text):
        raw = text.encode() + b"\0"
        return raw + b"\0" * (-len(raw) % 4)

    return padded("/n_set") + padded(",isf") + struct.pack(">i", node) + padded(knob) + struct.pack(">f", value)


@pytest.mark.parametrize("held,status,reason", [(4.0, mg.APPLIED, ""), (0.0, mg.REJECTED, mg.MISMATCH)])
def test_a_knob_is_asked_back_from_the_server(held, status, reason):
    calls = []

    def transport(messages, _timeout, is_final):
        calls.extend(messages)
        packet = _reply(999, "low", held)
        assert is_final(packet) and not is_final(_reply(999, "gain", 0.5))
        return [packet]

    outcome = mg.confirm_knob(transport, 999, "low", 4.0)
    assert calls == [("/n_set", 999, "low", 4.0), ("/s_get", 999, "low")]
    assert (outcome.status, outcome.reason) == (status, reason)


def test_the_runtime_turns_both_knobs_and_stops_on_a_refusal():
    from rob_box_mcp_tools.engine.renardo_runtime import RenardoRuntime

    runtime = RenardoRuntime.__new__(RenardoRuntime)
    asked, runtime._log = [], lambda *a: None

    def exchange(calls, _timeout, _final):
        knob, value = calls[0][2], calls[0][3]
        asked.append(knob)
        return [_reply(RenardoRuntime.MASTER_NODE, knob, value if knob == "low" else 0.0)]

    runtime._osc_exchange = exchange
    assert runtime.turn_master({"low": 4.0}).applied
    refused = runtime.turn_master({"high": 4.0, "low": 4.0})
    assert not refused.applied and asked == ["low", "high"]
