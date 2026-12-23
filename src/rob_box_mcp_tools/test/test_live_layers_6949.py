"""Диджейские ходы словами на живом синт-треке (rob_box_project#6949): «убери бас», «оставь одни барабаны», «верни
всё», «развивай». Форма и ноты трека те же, меняется только, какие слои слышно: убранный слой молчит с ближайшего такта
и в следующих вариациях, а его строка на мостике — закомментирована. Ход со слоем — дело этого трека: следующий трек
сета приходит полным и заново не собирается.

Настоящие тулы + ``PlayerOwner`` + ``RenardoAdapter`` + ``compose``/``render`` на симуляторе клока; сколько тактов ждать
слоя и какие слои есть — по ядру (``rob_box_music.layers``).
"""

import logging
from dataclasses import replace

import pytest

from rob_box_dialog_host.music_player_state import parse_music_code
from rob_box_mcp_tools.engine import live_set
from rob_box_mcp_tools.engine.live_code import bar_at, code_lines
from rob_box_mcp_tools.engine.live_set import phrase_starts
from rob_box_mcp_tools.engine.session import SetSession
from rob_box_music import knowledge as kn
from rob_box_music.layers import LayerCut, enters_in, enters_phrase
from rob_box_music.model import sounding
from rob_box_music.render.renardo import render

from .test_edit_music_4029 import _events, _live_rig, _no_new_order, _tools as _backing_tools
from .test_engine_session import _rig, _started
from .test_live_single_track_6949 import _edit, _order, _program, _sounding
from .test_set_edit_6949 import _next, _quiet_log, _recipe, _set
from .test_set_edit_6949 import _sounding as _set_sounding

pytestmark = pytest.mark.unit

NO_BASS = "Робот, убери бас"
BASS_BACK = "Робот, верни бас"
ONLY_DRUMS = "Робот, оставь одни барабаны"
ALL_BACK = "Робот, верни всё"
DEVELOP = "Робот, развивай тему"
DRUMS = frozenset(kn.LAYERS["drums"].roles)


@pytest.fixture(autouse=True)
def _build_in_place(monkeypatch):
    """Вариация и следующий трек собираются сразу: на симуляторе клок не ждёт фонового потока."""
    monkeypatch.setattr(live_set, "_start_thread", lambda fn: fn())
    monkeypatch.setitem(SetSession.__init__.__kwdefaults__, "submit", lambda fn: fn())


def _heard(track):
    """Слои, которые слышно хоть где-нибудь в форме, — по ядру."""
    return frozenset().union(*(sounding(track, i) for i in range(len(track.form.sections))))


def _card(rig):
    """Последняя карточка кода на мостике: ``(строки, номера переписанных)``."""
    body = parse_music_code(rig.sent_code[-1])
    return body["lines"], body["changed"]


def _playing(rig):
    """Живой одиночный трек, звучит вариация 1: ``(тул заказа, трек, границы фраз)``."""
    req, track_id, start, form = _order(rig)
    starts = phrase_starts(start, form, 16, 0)
    rig.clock.run_until(starts[0] + 6)
    return req, track_id, starts


def test_the_bass_leaves_on_the_bar_and_stays_away_until_it_is_asked_back():
    rig = _rig()
    req, track_id, starts = _playing(rig)
    recipe, (whole, _) = req.editor.recipes.get(track_id), _card(rig)
    slot = render(recipe.model(1), recipe.deck).slots["bass"]
    row = next(i for i, line in enumerate(whole) if line.startswith(f"{slot} >> "))

    gone = _edit(req, NO_BASS)

    assert gone.success and gone.data["changes"] == ["no_bass"] and gone.data["heard"] is True, gone
    assert gone.data["message"] == "Убрал бас."
    assert _sounding(req, track_id) == _program(req, track_id, 1)  # та же вариация, без баса
    assert _heard(req.editor.recipes.get(track_id).model(1)) == _heard(recipe.model(1)) - {"bass"}
    lines, changed = _card(rig)
    assert lines[row] == f"# {whole[row]}" and changed == [row]  # на мостике строка закомментирована, и только она

    rig.clock.run_until(starts[1] + 1)
    assert _sounding(req, track_id) == _program(req, track_id, 2)  # следующая вариация — тоже без баса
    assert "bass" not in _heard(req.editor.recipes.get(track_id).model(2)) and _card(rig)[0][row].startswith("# ")

    assert _edit(req, BASS_BACK).data["changes"] == ["bass_back"]
    assert req.editor.recipes.get(track_id).cut == LayerCut()
    assert req.editor.recipes.get(track_id).model(2) == recipe.model(2)  # трек снова как заказан
    assert _sounding(req, track_id) == _program(req, track_id, 2) and not _card(rig)[0][row].startswith("#")
    assert [e["track_id"] for e in _started(rig)] == [track_id]
    assert not [w for w in rig.log.warnings() if "[live]" in w or "[edit]" in w]


def test_only_the_drums_are_left_and_everything_comes_back_as_composed():
    rig = _rig()
    req, track_id, _starts = _playing(rig)
    whole = req.editor.recipes.get(track_id).model(1)

    assert _edit(req, ONLY_DRUMS).data["changes"] == ["only_drums"]

    left = req.editor.recipes.get(track_id).model(1)
    assert _heard(left) == DRUMS & set(whole.parts)
    assert all(sounding(left, i) for i in range(len(left.form.sections)))  # и в брейке: ни одной немой секции
    slots = render(whole, "A").slots
    assert [line.startswith("# ") for line in _card(rig)[0][1:]] == [
        role not in DRUMS for role in sorted(whole.parts, key=list(live_code_order(whole, slots)).index)]

    assert _edit(req, ALL_BACK).data["changes"] == ["all_back"]
    assert req.editor.recipes.get(track_id).model(1) == whole
    assert _sounding(req, track_id) == _program(req, track_id, 1)


def live_code_order(track, slots):
    """Роли трека в порядке строк карточки."""
    players = {slot: role for role, slot in slots.items()}
    return [players[line.split(" >> ")[0]] for line in code_lines(track, slots)[1:]]


def test_develop_puts_the_next_variation_now_and_the_phrases_go_on_from_it(caplog):
    caplog.set_level(logging.INFO)
    rig = _rig()
    req, track_id, starts = _playing(rig)
    before = _sounding(req, track_id)

    result = _edit(req, DEVELOP)

    assert result.success and result.data["changes"] == ["vary"], result
    assert rig.clock.beat < starts[1]  # не ждали конца фразы
    assert _sounding(req, track_id) == _program(req, track_id, 2) and _sounding(req, track_id)[1] != before[1]
    rig.clock.run_until(starts[2] + 1)
    assert [a["variation"] for a in req.live.conductor.applied] == [1, 3, 4]  # ни пропуска, ни повтора
    assert _sounding(req, track_id) == _program(req, track_id, 4)
    assert not [w for w in rig.log.warnings() if "[live]" in w]


def test_a_layer_that_the_form_keeps_silent_for_now_says_when_it_enters():
    """«Верни мелодию» в интро: мелодия по форме ещё молчит — «вернул» без срока звучало бы неправдой."""
    rig = _rig()
    req, track_id, start, _form = _order(rig)
    rig.clock.run_until(start + 5)
    assert _edit(req, "Робот, убери мелодию").data["changes"] == ["no_melody"]

    result = _edit(req, "Робот, верни мелодию")

    whole = req.editor.recipes.get(track_id).model()
    now = bar_at(whole, rig.clock.beat, start)
    waits = enters_in(whole, frozenset(kn.LAYERS["melody"].roles), now, loops=True)
    assert waits and result.data["changes"] == ["melody_back"] and result.data["heard"] is False
    assert enters_phrase(waits) in result.data["message"].lower(), result.data["message"]

    again = _edit(req, "Робот, верни мелодию").data  # она на месте: предел, и срок — тот же вопрос
    assert again["changes"] == [] and again["limited"] == ["melody_back"] and "такт" in again["message"]


def test_a_layer_the_track_does_not_have_and_the_last_one_are_said_so():
    rig = _rig()
    req, track_id, _starts = _playing(rig)
    recipe = req.editor.recipes.get(track_id)
    req.editor.recipes.remember(track_id, replace(recipe, roles=tuple(r for r in recipe.roles if r != "lead")))
    before = _sounding(req, track_id)

    absent = _edit(req, "Робот, убери мелодию").data
    assert absent["missing"] == ["no_melody"] and absent["changes"] == [] and "нет" in absent["message"], absent

    for words in ("Робот, оставь одни барабаны", "Робот, убери барабаны"):
        last = _edit(req, words)
    assert not last.success and last.data["message"] == kn.EDIT_REFUSALS["last_layer"]
    assert _heard(req.editor.recipes.get(track_id).model(1)) == DRUMS & set(recipe.roles)  # тишины не вышло
    assert _sounding(req, track_id)[1] != before[1]


def test_a_layer_move_in_a_set_is_for_the_playing_track_only():
    rig, first = _set()
    queued, bpm = len(_events(rig, "queued")), rig.dj._session.bpm
    rig.clock.run_until(phrase_starts(first["start_beat"], first["form_beats"])[0] + 6)

    assert _edit(rig.req, NO_BASS).data["changes"] == ["no_bass"]

    assert _recipe(rig, first).cut == LayerCut(muted=frozenset({"bass"}))
    assert _set_sounding(rig, first) == _program(rig.req, first["track_id"], 1)
    assert len(_events(rig, "queued")) == queued and rig.dj._session.bpm == bpm  # следующий трек не пересобран
    second = _next(rig, first)
    assert _recipe(rig, second).cut == LayerCut() and "bass" in _heard(_recipe(rig, second).model())
    assert _set_sounding(rig, second) == _program(rig.req, second["track_id"], 0)
    assert _quiet_log(rig) and not _events(rig, "rejected")


def test_under_the_rap_layers_move_but_the_beat_does_not_jump_ahead():
    """Бит выступления: «убери бас» — можно, форма и сетка те же; «развивай» смены рисунка посреди куплета не ставит."""
    rig = _live_rig()
    req, tool = _backing_tools(rig)
    backing = req.execute(intent="backing", text="", mood="groove", min_seconds=60.0).data
    rig.clock.run_until(backing["start_beat"] + 6.3)
    req.order = _no_new_order

    gone = tool.execute(heard_text=NO_BASS).data
    assert gone["changes"] == ["no_bass"] and gone["backing"] is True and gone["heard"] is True
    struck = len(rig.journal)
    more = tool.execute(heard_text=DEVELOP).data
    assert more["ok"] and more["kept"] == ["vary"] and more["changes"] == [] and len(rig.journal) == struck
    rig.clock.run_until(backing["end_beat"] + 0.01)
    assert [e["track_id"] for e in _events(rig, "finished")] == [backing["track_id"]]
