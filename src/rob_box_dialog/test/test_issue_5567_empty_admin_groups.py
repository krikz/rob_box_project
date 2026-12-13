"""Пустая группа тулов не вытесняет статус (rob_box_project#5567).

Живой ход 12.12.2026 13:21:44Z, голос, ядро 0.7.51: на «Робот, какие ноды сейчас живы?» группа ``nodes`` открылась
словом «ноды», но её тул ``ros2_node_status`` Личности не виден. Группа была названа и пуста: тулов она не добавила, а
группу по умолчанию ``status`` сняла. В срезе остались шесть всегда-видимых тулов, и модель пошла в веб-поиск про
криптовалюту. Для лиц, графа ROS и VESC это уже было учтено списком; узлы, журналы и метрики в него не входили.
"""

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.agents import agent_spec, tools_for
from rob_box_dialog.session import Session
from rob_box_dialog.tools_view import available_tools, groups_for

STATUS = set(kn.TOOL_GROUPS["status"].tools)
ADMIN = {"read_logs", "ros2_node_status", "container_status", "show_metrics"}
#: Реплики голосом: первая - дословно из живого хода, остальные - из карточки.
VOICE_PHRASES = [
    ("Робот, какие ноды сейчас живы?", "nodes"),
    ("покажи логи voice-assistant", "logs"),
    ("покажи метрики cpu", "telemetry"),
    ("что с контейнерами", "containers"),
]


def _names(text, agent):
    return {tool.name for tool in available_tools(Session(agent).snapshot, None, agent, text)}


@pytest.mark.parametrize("text,group", VOICE_PHRASES)
def test_group_without_tools_for_the_voice_is_not_opened_and_status_stays(text, group):
    groups = groups_for(Session("personality").snapshot, text, agent="personality")
    assert group not in groups, "у голоса нет ни одного тула этой группы"
    assert "status" in groups, "ни одна группа с тулами не названа: срез берёт группу по умолчанию"
    names = _names(text, "personality")
    assert STATUS <= names
    assert not ADMIN & names, "тулы оператора голосу по-прежнему не видны"


@pytest.mark.parametrize("agent", ["telegram", "operator"])
@pytest.mark.parametrize(
    "text,group,tool",
    [
        ("Робот, какие ноды сейчас живы?", "nodes", "ros2_node_status"),
        ("покажи логи voice-assistant", "logs", "read_logs"),
        ("покажи метрики cpu", "telemetry", "show_metrics"),
        ("что с контейнерами", "containers", "container_status"),
    ],
)
def test_agents_that_own_the_tools_keep_their_slice(agent, text, group, tool):
    assert group in groups_for(Session(agent).snapshot, text, agent=agent)
    assert tool in _names(text, agent)


def test_every_group_the_voice_can_open_gives_it_at_least_one_tool():
    """Правило общее, не список: какой бы группой ни назвали реплику, названная голосу группа не бывает пустой."""
    session = Session("personality")
    own = set(tools_for(agent_spec("personality"), session.snapshot.owners))
    opened = set()
    for name, group in kn.TOOL_GROUPS.items():
        for stem in group.stems:
            if name in groups_for(session.snapshot, f"робот {stem}", agent="personality"):
                opened.add(name)
                assert set(group.tools) & own, name
    assert {"music", "volume", "navigation", "status"} <= opened, "проверка не пустая: группы голоса открываются"


def test_named_group_with_tools_still_wins_over_the_default():
    """Группа с тулами у голоса по-прежнему снимает умолчание: правка касается только пустых."""
    groups = groups_for(Session("personality").snapshot, "сделай громче", agent="personality")
    assert "volume" in groups and "status" not in groups


def test_empty_group_next_to_a_real_one_just_drops_out():
    groups = groups_for(Session("personality").snapshot, "покажи логи и сделай громче", agent="personality")
    assert "logs" not in groups and "volume" in groups and "status" not in groups
