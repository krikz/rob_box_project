"""Шаг вереницы называют словами, а не кодом и не словом чужого класса (ядро 0.7.148).

Стенд HIL 18.12.2026 07:28:21Z: итог вереницы «Не запомнил: настройка. Не подъехал: Пётр Сергеевич. Голос знакомый,
но не уверен чей — запоминать не буду.» - факт ``memory_save`` длиннее ``CHAIN_LABEL_MAX_CHARS`` шаг называл словом
класса ``action.local`` («настройка»). Теперь - «факт».

По коду (живьём не наблюдалось): первым строковым аргументом шаг называл и код - ``name_person(id, name)`` звучал бы
«p_0003» вместо имени, ``memory_save`` с длинным фактом и ``speaker_id`` - «spk_7». Аргументы ``id``/``*_id`` шаг не
называют.
"""

from rob_box_dialog import action_chain as ac
from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.command import ToolCall

LONG_FACT = "Пётр Сергеевич просил напомнить про совещание в три часа"


def _summary(*calls, status="rejected"):
    chain = ac.chain_of(calls)
    return ac.summary([ac.StepOutcome(step, status) for step in chain.steps])


def test_long_fact_is_a_fact_not_a_setting():
    assert len(LONG_FACT) > kn.CHAIN_LABEL_MAX_CHARS
    said = _summary(ToolCall(kn.MEMORY_SAVE_TOOL, {"fact": LONG_FACT, "category": "general"}))
    assert phrases.text("chain.missed.save", items="факт") in said
    assert "настройка" not in said


def test_stand_0728_chain_names_the_fact_and_the_person():
    said = _summary(
        ToolCall(kn.MEMORY_SAVE_TOOL, {"fact": LONG_FACT, "category": "general"}),
        ToolCall(kn.FIND_TOOL, {"name": "Пётр Сергеевич"}),
    )
    assert said.startswith(phrases.text("chain.missed.save", items="факт"))
    assert phrases.text("chain.missed.approach", items="Пётр Сергеевич") in said
    assert "настройка" not in said


def test_speaker_id_is_a_code_not_a_name():
    call = ToolCall(kn.MEMORY_SAVE_TOOL, {"fact": LONG_FACT, "category": "general", "speaker_id": "spk_7"})
    assert ac.step_label(call) == ""
    assert "spk_7" not in _summary(call)


def test_face_id_does_not_name_the_step_the_name_does():
    assert ac.step_label(ToolCall("name_person", {"id": "fff371fe", "name": "Кирилл"})) == "Кирилл"
    assert ac.step_label(ToolCall("find_similar", {"id": "71cda108"})) == ""
    said = _summary(ToolCall("find_similar", {"id": "71cda108"}), status="done")
    assert "71cda108" not in said and kn.CHAIN_TOOL_NOUNS["find_similar"] in said


def test_short_fact_and_waypoint_still_name_themselves():
    assert ac.step_label(ToolCall(kn.MEMORY_SAVE_TOOL, {"fact": "Любит чай", "category": "general"})) == "Любит чай"
    assert ac.step_label(ToolCall("navigate_to_waypoint", {"waypoint": "санузел"})) == "санузел"
