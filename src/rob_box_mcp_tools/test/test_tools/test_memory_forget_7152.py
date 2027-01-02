"""#7152: тул ``memory_forget`` - «забудь, что я люблю чай», «сотри всё, что знаешь обо мне».

Контракт:
  1. Стирает только записи того, кто говорит (``speaker_id`` кладёт диалог); без собеседника - ``no_person``.
  2. Всё разом - после согласия: сначала отказ ``needs_forget_confirmation`` с числом записей; ``confirm`` без вопроса
     этому же человеку или в ту же секунду - снова вопрос.
  3. Успех - ``forgot``, тексты, которые стёрла память; ``fact`` - они же строкой для фразы «Забыл: …».
  4. Стирать нечего - отказ со своей причиной, а не успех; тексты стёртого в журнал не попадают.
"""

import importlib.util
import sys
import types
from pathlib import Path
from types import SimpleNamespace

import pytest
from rob_box_dialog import knowledge as kn
from rob_box_dialog.memory import has_evidence
from rob_box_dialog_host.voice_memory import VoiceMemory

_PKG = Path(__file__).resolve().parents[2] / "rob_box_mcp_tools"
SASHA, BORIS = "spk_sasha", "spk_boris"
TEA, ALLERGY = "Любит зелёный чай", "Аллергия на орехи"

pytestmark = pytest.mark.unit


@pytest.fixture
def module(monkeypatch):
    """``tools/memory.py`` без пакета тулов: его ``__init__`` тянет ROS2."""
    tools_pkg = types.ModuleType("rob_box_mcp_tools.tools")
    tools_pkg.__path__ = [str(_PKG / "tools")]
    monkeypatch.setitem(sys.modules, "rob_box_mcp_tools.tools", tools_pkg)
    loaded = None
    for short in ("face_notes", "memory"):
        full = f"rob_box_mcp_tools.tools.{short}"
        monkeypatch.delitem(sys.modules, full, raising=False)
        spec = importlib.util.spec_from_file_location(full, _PKG / "tools" / f"{short}.py")
        loaded = importlib.util.module_from_spec(spec)
        monkeypatch.setitem(sys.modules, full, loaded)
        spec.loader.exec_module(loaded)
    return loaded


@pytest.fixture
def memory(tmp_path):
    store = VoiceMemory(db_path=str(tmp_path / "voice_memory.db"), session_id="issue_7152")
    for fact in (TEA, ALLERGY):
        store.save_fact(fact, speaker_id=SASHA)
    store.save_fact(TEA, speaker_id=BORIS)
    yield store
    store.close()


class Clock:
    now = 1000.0

    def __call__(self):
        return self.now


@pytest.fixture
def clock():
    return Clock()


@pytest.fixture
def tool(module, memory, clock):
    made = module.MemoryForgetTool(SimpleNamespace(voice_memory=memory), clock=clock)
    made.logged = []
    made.log_info = made.logged.append
    return made


def _facts(memory, speaker_id):
    rows = memory.conn.execute("SELECT fact FROM voice_facts WHERE speaker_id = ?", (speaker_id,))
    return [row["fact"] for row in rows]


def test_one_record_goes_and_is_named(tool, memory):
    result = tool.execute(fact="люблю зелёный чай", speaker_id=SASHA)
    assert not result.success and result.data["reason"] == kn.NOTHING_TO_FORGET_REASON  # «люблю» в записи нет
    result = tool.execute(fact="чай", speaker_id=SASHA)
    assert result.success and result.data["forgot"] == [TEA] and result.data["fact"] == TEA
    assert _facts(memory, SASHA) == [ALLERGY] and _facts(memory, BORIS) == [TEA]
    assert has_evidence(kn.MEMORY_FORGET_TOOL, result.data)


def test_everything_asks_and_then_erases(tool, memory, clock):
    asked = tool.execute(everything=True, speaker_id=SASHA)
    assert not asked.success and asked.data == {"status": "rejected", "reason": kn.FORGET_CONFIRM_REASON, "count": 2}
    assert len(_facts(memory, SASHA)) == 2, "до «да» не стёрто ничего"
    clock.now += 5
    done = tool.execute(everything=True, confirm=True, speaker_id=SASHA)
    assert done.success and done.data["everything"] is True and done.data["count"] == 2
    assert _facts(memory, SASHA) == [] and _facts(memory, BORIS) == [TEA]


def test_the_model_cannot_erase_everything_in_one_call(tool, memory, clock):
    """``confirm`` от модели без вопроса, сразу за ним и на вопрос другому человеку - снова вопрос."""
    everything = {"everything": True, "confirm": True}
    assert tool.execute(speaker_id=SASHA, **everything).data["reason"] == kn.FORGET_CONFIRM_REASON
    assert tool.execute(speaker_id=SASHA, **everything).data["reason"] == kn.FORGET_CONFIRM_REASON
    clock.now += 5
    assert tool.execute(speaker_id=BORIS, **everything).data["reason"] == kn.FORGET_CONFIRM_REASON
    clock.now += 5
    assert tool.execute(speaker_id=SASHA, **everything).data["reason"] == kn.FORGET_CONFIRM_REASON
    clock.now += 200
    assert tool.execute(speaker_id=SASHA, **everything).data["reason"] == kn.FORGET_CONFIRM_REASON, "вопрос устарел"
    assert len(_facts(memory, SASHA)) == 2 and len(_facts(memory, BORIS)) == 1


@pytest.mark.parametrize("args,reason", [
    ({"fact": "собака"}, kn.NOTHING_TO_FORGET_REASON),
    ({"everything": True}, kn.NOTHING_RECORDED_REASON),
    ({"everything": True, "confirm": True}, kn.NOTHING_RECORDED_REASON),
])
def test_nothing_to_erase_is_a_refusal(tool, args, reason):
    """О незнакомом не записано ничего - вопроса «Стереть всё?» нет, «забыл» не говорится."""
    result = tool.execute(speaker_id="spk_new", **args)
    assert not result.success and result.data["reason"] == reason


def test_without_a_person_or_a_record_nothing_happens(tool, memory):
    refused = tool.execute(everything=True, confirm=True)
    assert not refused.success and refused.data["reason"] == kn.NO_PERSON_REASON
    assert not tool.execute(fact="  ", speaker_id=SASHA).success
    assert len(_facts(memory, SASHA)) == 2 and len(_facts(memory, BORIS)) == 1


def test_many_records_are_named_by_three_and_a_number(tool, memory):
    for number in range(3):
        memory.save_fact(f"Чай номер {number}.", speaker_id=SASHA)
    data = tool.execute(fact="чай", speaker_id=SASHA).data
    assert data["count"] == 4 and data["fact"] == "Чай номер 2; Чай номер 1; Чай номер 0 и ещё 1"


def test_the_log_does_not_keep_what_was_forgotten(tool):
    tool.execute(fact="чай", speaker_id=SASHA)
    tool.execute(fact="орехи", speaker_id=SASHA)
    assert tool.logged and not any("чай" in line.lower() or "орех" in line.lower() for line in tool.logged)


def test_a_broken_memory_is_an_error_not_forgotten(tool, memory):
    tool.log_error = lambda _line: None
    memory.conn.execute("DROP TABLE voice_facts")
    result = tool.execute(fact="чай", speaker_id=SASHA)
    assert not result.success and not result.data
