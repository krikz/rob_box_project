"""Smoke test: import MemoryContextTool/MemorySaveTool/MemorySearchTool
without triggering rob_box_mcp_tools/tools/__init__.py (which loads
nav2_msgs, action_msgs, etc. — ROS2-only).

Strategy: import the module file directly via importlib + spec_from_file_location,
bypassing the package __init__. This lets us test the speaker_id plumbing
on CI builders that don't have rclpy installed.
"""
import asyncio
import importlib.util
import sys
import types
from pathlib import Path
from unittest.mock import MagicMock

from rob_box_harness.encounter import EncounterChannel, EncounterSeam
from rob_box_harness.identity import Acquaintance, MemoryIdentitySeam
from rob_box_harness.memory import InMemoryStore


# ---------------------------------------------------------------------------
# Import bootstrap: load ``tools/memory.py`` without loading the package
# __init__.py (which transitively imports rclpy/nav2_msgs).
# ---------------------------------------------------------------------------

# Build a fake ``rob_box_mcp_tools`` package namespace and a sibling
# ``..base`` module.
_PKG_NAME = "rob_box_mcp_tools"
_TOOLS_NAME = f"{_PKG_NAME}.tools"
_BASE_NAME = f"{_TOOLS_NAME}.base"


def _install_base_module() -> None:
    """Provide a minimal ``rob_box_mcp_tools.tools.base`` shim."""
    base_src = (
        "from dataclasses import dataclass\n"
        "from enum import Enum\n"
        "from typing import Any, Dict, List, Optional\n"
        "from abc import ABC, abstractmethod\n"
        "class ToolExecutionType(Enum):\n"
        "    INSTANT='instant'; FAST='fast'; MEDIUM='medium'; LONG='long'\n"
        "@dataclass\n"
        "class MCPToolParameter:\n"
        "    name: str; type: str; description: str\n"
        "    required: bool = True\n"
        "    enum: Optional[List[str]] = None\n"
        "    properties: Optional[Dict[str, Any]] = None\n"
        "    items: Any = None\n"
        "    default: Any = None\n"
        "    def to_json_schema(self) -> Dict[str, Any]:\n"
        "        out = {'type': self.type, 'description': self.description}\n"
        "        if self.enum is not None: out['enum'] = self.enum\n"
        "        if self.default is not None: out['default'] = self.default\n"
        "        return out\n"
        "@dataclass\n"
        "class MCPToolResult:\n"
        "    success: bool\n"
        "    data: Optional[Dict[str, Any]] = None\n"
        "    error: Optional[str] = None\n"
        "    message: Optional[str] = None\n"
        "    def to_dict(self) -> Dict[str, Any]:\n"
        "        r = {'success': self.success}\n"
        "        if self.data is not None: r['data'] = self.data\n"
        "        if self.error is not None: r['error'] = self.error\n"
        "        if self.message is not None: r['message'] = self.message\n"
        "        return r\n"
        "class MCPTool(ABC):\n"
        "    def __init__(self, node=None): self.node = node\n"
        "    @property\n"
        "    @abstractmethod\n"
        "    def name(self): pass\n"
        "    @property\n"
        "    @abstractmethod\n"
        "    def description(self): pass\n"
        "    @property\n"
        "    @abstractmethod\n"
        "    def parameters(self): pass\n"
        "    @abstractmethod\n"
        "    def execute(self, **kw): pass\n"
        "    def log_info(self, msg): pass\n"
        "    def log_error(self, msg): pass\n"
    )
    base = types.ModuleType(_BASE_NAME)
    exec(base_src, base.__dict__)
    sys.modules[_BASE_NAME] = base


def _install_memory_module() -> None:
    """Load the actual ``tools/memory.py`` source bypassing the package."""
    memory_path = (
        Path(__file__).resolve().parent.parent.parent
        / "rob_box_mcp_tools"
        / "tools"
        / "memory.py"
    )
    spec = importlib.util.spec_from_file_location(
        f"{_TOOLS_NAME}.memory", str(memory_path)
    )
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Failed to load spec for {memory_path}")
    module = importlib.util.module_from_spec(spec)
    # Set ``__package__`` so relative imports ``from ..base import ...`` work
    # even though we loaded the file directly (not via package __init__).
    module.__package__ = _TOOLS_NAME
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _ensure_packages() -> None:
    """Register the package namespace so ``from ..base import ...`` resolves.

    The real ``rob_box_mcp_tools/__init__.py`` and
    ``rob_box_mcp_tools/tools/__init__.py`` import ROS2-only modules
    (``nav2_msgs``, ``action_msgs`` …) at module load time, so we cannot
    import them in CI. We exec the ``__init__.py`` *sources* manually
    (they have no side-effect imports beyond docstrings/version), then
    wire up a parent package with a real ``__path__`` so relative
    imports (``from ..base``) work.
    """
    pkg_root = (
        Path(__file__).resolve().parent.parent.parent
        / "rob_box_mcp_tools"
    )
    tools_dir = pkg_root / "tools"

    # Parent package: rob_box_mcp_tools (needs __path__ for ``..`` imports).
    if _PKG_NAME not in sys.modules:
        parent = types.ModuleType(_PKG_NAME)
        parent.__path__ = [str(pkg_root)]
        sys.modules[_PKG_NAME] = parent
    # Sibling: rob_box_mcp_tools.tools.
    if _TOOLS_NAME not in sys.modules:
        tools_pkg = types.ModuleType(_TOOLS_NAME)
        tools_pkg.__path__ = [str(tools_dir)]
        sys.modules[_TOOLS_NAME] = tools_pkg

    # Exec the parent ``__init__.py`` (has only docstring + version).
    parent_init = pkg_root / "__init__.py"
    if parent_init.exists():
        with open(parent_init, encoding="utf-8") as fh:
            code = fh.read()
        exec(compile(code, str(parent_init), "exec"), sys.modules[_PKG_NAME].__dict__)

    # The ``tools/__init__.py`` would import every tool module
    # (navigation, music, …) and most of them require ``rclpy``. We need
    # only ``tools.memory`` for these tests, so leave the tools package
    # namespace empty (no exec, no per-tool imports).

    # ``rob_box_mcp_tools.base`` — real file, no ROS deps.
    base_src = (pkg_root / "base.py").read_text(encoding="utf-8")
    base_mod = types.ModuleType(f"{_PKG_NAME}.base")
    exec(compile(base_src, str(pkg_root / "base.py"), "exec"), base_mod.__dict__)
    sys.modules[f"{_PKG_NAME}.base"] = base_mod

    # ``rob_box_mcp_tools.tools.base`` (relative import target).
    _install_base_module()

    # Finally: ``rob_box_mcp_tools.tools.memory`` — the module under test.
    _install_memory_module()


_ensure_packages()
memory_mod = sys.modules[f"{_TOOLS_NAME}.memory"]

MemorySaveTool = memory_mod.MemorySaveTool
MemorySearchTool = memory_mod.MemorySearchTool
MemoryContextTool = memory_mod.MemoryContextTool


# ---------------------------------------------------------------------------
# In-memory fake of VoiceMemory: same surface as the real one but no SQLite.
# ---------------------------------------------------------------------------


class _FakeMemory:
    def __init__(self) -> None:
        self._turns: list[dict] = []
        self._facts: list[dict] = []
        self._next_turn = 0
        self._next_fact = 0
        self.embedder = type(
            "E", (), {"is_available": staticmethod(lambda: False)}
        )()

    def save_turn(self, role, content, *, session_id=None, speaker_id=None) -> int:
        self._next_turn += 1
        self._turns.append(
            {
                "id": self._next_turn, "role": role, "content": content,
                "session_id": session_id, "speaker_id": speaker_id,
            }
        )
        return self._next_turn

    def save_fact(self, fact, category="general", *, speaker_id=None) -> int:
        self._next_fact += 1
        self._facts.append(
            {
                "id": self._next_fact, "fact": fact, "category": category,
                "speaker_id": speaker_id,
            }
        )
        return self._next_fact

    def get_facts(self, category=None, limit=20, *, speaker_id=None):
        out = []
        for f in self._facts:
            if category and f["category"] != category:
                continue
            if speaker_id and f["speaker_id"] != speaker_id and f["speaker_id"] is not None:
                continue
            out.append(f)
            if len(out) >= limit:
                break
        return out

    def search(self, query, limit=5, *, speaker_id=None, browse_when_empty: bool = False):
        # #4956: флаг принимаем, каталог фактов не моделируем — его покрывает
        # test_issue_4956_fact_browse_fallback.py. Без параметра memory_search
        # падает TypeError на browse_when_empty=True.
        del browse_when_empty
        out = []
        for t in self._turns:
            if (
                speaker_id
                and t["speaker_id"] != speaker_id
                and t["speaker_id"] is not None
            ):
                continue
            if query.lower() in t["content"].lower():
                out.append(
                    {
                        "id": t["id"], "role": t["role"],
                        "content": t["content"],
                        "session_id": t["session_id"],
                        "speaker_id": t["speaker_id"],
                        "score": 1.0, "source": "fts",
                    }
                )
                if len(out) >= limit:
                    break
        return out

    def get_context(self, limit=10, query=None, *, speaker_id=None):
        return {
            "recent_turns": [
                {
                    "id": t["id"], "role": t["role"],
                    "content": t["content"],
                    "session_id": t["session_id"],
                    "speaker_id": t["speaker_id"],
                }
                for t in self._turns
            ][:limit],
            "facts": self.get_facts(speaker_id=speaker_id),
            "total_turns": len(self._turns),
            "sessions": 1,
            "vec_enabled": False,
            "current_session": "issue_1770",
        }

    def format_facts_for_prompt(self, *, speaker_id=None) -> str:
        facts = self.get_facts(speaker_id=speaker_id)
        if not facts:
            return ""
        return "Known user facts:\n" + "\n".join(f"- {f['fact']}" for f in facts)

    def get_stats(self) -> dict:
        return {
            "turn_count": len(self._turns),
            "session_count": 1,
            "fact_count": len(self._facts),
            "vec_count": 0,
            "db_size_kb": 0,
            "vec_enabled": False,
            "ollama_available": False,
            "current_session": "issue_1770",
        }


class _FakeNode:
    def __init__(self, current_speaker_id=None) -> None:
        self.voice_memory = _FakeMemory()
        # Issue #2442 — фоллбэк в tools/memory.py теперь читает
        # ``EncounterSeam.current()`` вместо приватного поля
        # ``current_speaker_id``. Идентичность — эфемерная (InMemoryStore),
        # как и в реальном mcp_server.
        self._encounter_seam = EncounterSeam(MemoryIdentitySeam(InMemoryStore()))
        if current_speaker_id:
            asyncio.run(
                self._encounter_seam.observe(
                    EncounterChannel.VOICE,
                    Acquaintance(id=current_speaker_id),
                    1.0,
                )
            )
        # Real ``MCPTool.log_info``/``log_error`` calls ``self.node.get_logger()``.
        self._logs: list[str] = []

    def get_logger(self):
        logger = MagicMock()
        logger.info.side_effect = self._logs.append
        logger.warning.side_effect = self._logs.append
        logger.error.side_effect = self._logs.append
        logger.debug.side_effect = self._logs.append
        return logger


# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------


class TestMemorySaveSpeakerScope:
    def test_save_persists_explicit_speaker_id(self):
        node = _FakeNode()
        tool = MemorySaveTool(node)
        result = tool.execute(
            fact="Денчик любит лыжи", speaker_id="denchik-uuid"
        )
        assert result.success
        assert result.data["speaker_id"] == "denchik-uuid"
        assert node.voice_memory._facts[0]["speaker_id"] == "denchik-uuid"

    def test_save_falls_back_to_node_current_speaker_id(self):
        node = _FakeNode(current_speaker_id="denchik-uuid")
        tool = MemorySaveTool(node)
        result = tool.execute(fact="Денчик любит лыжи")
        assert result.success
        assert result.data["speaker_id"] == "denchik-uuid"
        assert node.voice_memory._facts[0]["speaker_id"] == "denchik-uuid"

    def test_save_without_any_speaker_is_refused_not_global(self):
        """#4023: «кто сейчас» пуст (незнакомец, спорный голос) и id нет - факт никому не пишется (раньше - общий)."""
        node = _FakeNode()
        result = MemorySaveTool(node).execute(fact="глобальный факт")
        assert not result.success
        assert result.data == {"status": "rejected", "reason": "no_person"}
        assert node.voice_memory._facts == []


class TestMemorySearchSpeakerScope:
    def test_search_filters_by_explicit_speaker_id(self):
        node = _FakeNode()
        node.voice_memory.save_turn("user", "Денчик про лыжи", speaker_id="denchik")
        node.voice_memory.save_turn("user", "Саша про музыку", speaker_id="sasha")
        tool = MemorySearchTool(node)
        result = tool.execute(query="лыжи", speaker_id="denchik")
        assert result.success
        assert result.data["speaker_id"] == "denchik"
        contents = [r["content"] for r in result.data["results"]]
        assert any("лыжи" in c for c in contents)
        assert not any("Саша" in c for c in contents)

    def test_search_falls_back_to_node_current_speaker_id(self):
        node = _FakeNode(current_speaker_id="denchik")
        node.voice_memory.save_turn("user", "Денчик про лыжи", speaker_id="denchik")
        node.voice_memory.save_turn("user", "Саша про музыку", speaker_id="sasha")
        tool = MemorySearchTool(node)
        result = tool.execute(query="про")
        assert result.success
        assert result.data["speaker_id"] == "denchik"
        contents = [r["content"] for r in result.data["results"]]
        assert all("Саша" not in c for c in contents)


class TestMemoryContextSpeakerScope:
    def test_context_filters_facts_by_explicit_speaker_id(self):
        node = _FakeNode()
        node.voice_memory.save_fact("Денчик любит лыжи", speaker_id="denchik")
        node.voice_memory.save_fact("Саша любит музыку", speaker_id="sasha")
        tool = MemoryContextTool(node)
        result = tool.execute(speaker_id="denchik")
        assert result.success
        fact_texts = [f["fact"] for f in result.data["facts"]]
        assert any("лыжи" in t for t in fact_texts)
        assert not any("Саша" in t for t in fact_texts)

    def test_context_falls_back_to_node_current_speaker_id(self):
        node = _FakeNode(current_speaker_id="denchik")
        node.voice_memory.save_fact("Денчик любит лыжи", speaker_id="denchik")
        node.voice_memory.save_fact("Саша любит музыку", speaker_id="sasha")
        tool = MemoryContextTool(node)
        result = tool.execute()
        assert result.success
        assert result.data["speaker_id"] == "denchik"
        fact_texts = [f["fact"] for f in result.data["facts"]]
        assert not any("Саша" in t for t in fact_texts)


class TestNoPersonNoWholeMemory:
    """#4023: без ``speaker_id`` и без «кто сейчас» (``mcp_server`` при contested/tentative/незнакомце ставит ∅)
    память о людях не читается и не пишется: ни поиска, ни контекста по памяти ВСЕХ людей."""

    @staticmethod
    def _filled(node):
        node.voice_memory.save_turn("user", "Саша пьёт зелёный чай", speaker_id="sasha")
        node.voice_memory.save_fact("Саша пьёт только зелёный чай", speaker_id="sasha")
        node.voice_memory.save_fact("общий факт без хозяина", speaker_id=None)
        return node

    def test_search_without_person_does_not_search_everyone(self):
        node = self._filled(_FakeNode())
        node.voice_memory.search = MagicMock(side_effect=AssertionError("поиск по всей памяти"))
        result = MemorySearchTool(node).execute(query="чай")
        assert not result.success
        assert result.data == {"status": "rejected", "reason": "no_person"}
        assert "Саша" not in (result.message or "")

    def test_context_without_person_gives_nobodys_turns_or_facts(self):
        node = self._filled(_FakeNode())
        node.voice_memory.get_context = MagicMock(side_effect=AssertionError("контекст всех"))
        node.voice_memory.format_facts_for_prompt = MagicMock(side_effect=AssertionError("факты всех"))
        result = MemoryContextTool(node).execute()
        assert not result.success
        assert result.data == {"status": "rejected", "reason": "no_person"}

    def test_node_without_encounter_seam_is_nobody_too(self):
        node = _node_with()  # узел без шва Встречи (speaker_id_enabled=false)
        for tool, args in ((MemorySaveTool, {"fact": "x"}), (MemorySearchTool, {"query": "x"}),
                           (MemoryContextTool, {})):
            result = tool(node).execute(**args)
            assert not result.success and result.data["reason"] == "no_person", tool.__name__
        assert node.voice_memory._facts == []

    def test_explicit_speaker_id_still_scopes_without_current_speaker(self):
        """Диалог v2 кладёт собеседника снимка сам (#3705): «кто сейчас» узла ему не нужен."""
        node = self._filled(_FakeNode())
        found = MemorySearchTool(node).execute(query="чай", speaker_id="sasha")
        assert found.success and found.data["speaker_id"] == "sasha" and found.data["total"] >= 1

    def test_reason_is_the_dialog_knowledge_key(self):
        from rob_box_dialog import knowledge as kn

        assert memory_mod._no_person().data["reason"] == kn.NO_PERSON_REASON


class TestSavedEventAndOneTable:
    """PR-11 #3705: ``remember`` отвечает ``saved{fact_id}``; запись и чтение — одна таблица ``voice_facts``."""

    @staticmethod
    def _node(tmp_path):
        from rob_box_dialog_host.voice_memory import VoiceMemory

        node = _FakeNode()
        node.voice_memory = VoiceMemory(db_path=str(tmp_path / "e2e_voice_memory.db"))  # отдельная БД, не /data
        return node

    def test_fact_saved_for_one_person_is_found_only_for_that_person(self, tmp_path):
        node = self._node(tmp_path)
        saved = MemorySaveTool(node).execute(fact="Саша любит зелёный чай", speaker_id="spk-sasha")
        assert saved.success and saved.data["event"] == "saved" and saved.data["fact_id"] >= 1
        found = MemorySearchTool(node).execute(query="чай", speaker_id="spk-sasha")
        other = MemorySearchTool(node).execute(query="чай", speaker_id="spk-boris")
        assert [r["content"] for r in found.data["results"] if r["kind"] == "fact"] == ["Саша любит зелёный чай"]
        assert [r for r in other.data["results"] if r["kind"] == "fact"] == []

    def test_save_without_row_id_is_not_saved(self):
        node = _FakeNode()
        node.voice_memory.save_fact = lambda *a, **k: 0
        result = MemorySaveTool(node).execute(fact="x", speaker_id="spk-sasha")
        assert not result.success and result.data is None


# ---------------------------------------------------------------------------
# Канал «дела -> лицо» (слово владельца 18.12.2026 13:38Z, стенд №72): факт о человеке в кадре - и к его лицу
# ---------------------------------------------------------------------------

face_notes_mod = sys.modules[f"{_TOOLS_NAME}.face_notes"]
SMOKER = "8de909a7"
SMOKING = "В санузле курил, над головой дым; попросил потушить сигарету"


class _Deeds:
    def __init__(self, ok=True) -> None:
        self.sent, self.ok = [], ok

    def send(self, face_id, text):
        self.sent.append((face_id, text))
        return self.ok


class TestMemorySaveAboutFace:
    def test_a_fact_about_a_face_is_kept_under_the_face_too_and_goes_to_the_face_owner(self):
        """Остановка маршрута: книжка маршрута (как раньше) и копия под лицом, дело - владельцу лиц на Vision."""
        node, deeds = _FakeNode(), _Deeds()
        result = MemorySaveTool(node, deeds=deeds).execute(fact=SMOKING, speaker_id="route_notes", about=SMOKER)
        assert result.success and result.data["fact_id"] == 1
        assert [f["speaker_id"] for f in node.voice_memory._facts] == ["route_notes", f"face:{SMOKER}"]
        assert (result.data["about"], result.data["face_fact_id"], result.data["deed_sent"]) == (SMOKER, 2, True)
        assert deeds.sent == [(SMOKER, SMOKING)]

    def test_the_face_id_forgives_case_and_spaces(self):
        node, deeds = _FakeNode(), _Deeds()
        result = MemorySaveTool(node, deeds=deeds).execute(fact="x", speaker_id="spk", about=" 8DE909A7 ")
        assert result.data["about"] == SMOKER and deeds.sent == [(SMOKER, "x")]

    def test_not_a_face_id_saves_as_before_and_says_why_the_face_got_nothing(self):
        node, deeds = _FakeNode(), _Deeds()
        result = MemorySaveTool(node, deeds=deeds).execute(fact="x", speaker_id="spk", about="Красный усач")
        assert result.success and result.data["about_ignored"] == "Красный усач" and "about" not in result.data
        assert [f["speaker_id"] for f in node.voice_memory._facts] == ["spk"]
        assert deeds.sent == []

    def test_without_about_nothing_changes(self):
        node, deeds = _FakeNode(), _Deeds()
        result = MemorySaveTool(node, deeds=deeds).execute(fact="x", speaker_id="spk")
        assert set(result.data) == {"event", "fact_id", "fact", "category", "speaker_id"} and deeds.sent == []

    def test_no_owner_is_still_refused_even_about_a_face(self):
        node, deeds = _FakeNode(), _Deeds()
        result = MemorySaveTool(node, deeds=deeds).execute(fact="x", about=SMOKER)
        assert not result.success and result.data["reason"] == "no_person"
        assert node.voice_memory._facts == [] and deeds.sent == []

    def test_without_ros_the_fact_is_still_kept_under_the_face(self):
        """Нода без издателей (тесты, CI без ROS): тема молчит, память лица - есть."""
        node = _FakeNode()
        result = MemorySaveTool(node).execute(fact="x", speaker_id="spk", about=SMOKER)
        assert result.success and result.data["deed_sent"] is False
        assert [f["speaker_id"] for f in node.voice_memory._facts] == ["spk", f"face:{SMOKER}"]

    def test_the_about_field_is_in_the_tool_schema_and_not_required(self):
        about = next(p for p in MemorySaveTool(_FakeNode(), deeds=_Deeds()).parameters if p.name == "about")
        assert not about.required and "faces" in about.description and "notes" in about.description


class _Facts:
    """Память с порядком «свежее первым», как ``VoiceMemory.get_facts``: строки владельца и старые общие (None)."""

    def __init__(self, rows, fail=False) -> None:
        self.rows, self.fail = rows, fail

    def get_facts(self, category=None, limit=20, *, speaker_id=None):
        if self.fail:
            raise RuntimeError("БД занята")
        return [r for r in self.rows if r["speaker_id"] in (speaker_id, None)][:limit]


def _row(fact, owner):
    return {"fact": fact, "speaker_id": owner}


class TestFaceNotes:
    def test_notes_are_only_the_face_own_facts_newest_first_and_capped(self):
        owner = f"face:{SMOKER}"
        rows = [_row("курил   в санузле\n18.12", owner), _row("старый общий факт", None),
                _row("чужое лицо", "face:aaaaaaaa"), _row("чинил кран", owner), _row("б", owner), _row("в", owner)]
        notes = face_notes_mod.face_notes(_Facts(rows), SMOKER)
        assert notes == ["курил в санузле 18.12", "чинил кран", "б"]
        assert len(face_notes_mod.face_notes(_Facts([_row("я" * 500, owner)]), SMOKER)[0]) == 200

    def test_faces_in_view_get_notes_others_stay_as_they_are(self):
        context = {"vision_context": "в кадре: незнакомое лицо", "faces": [
            {"id": SMOKER, "name": None}, {"id": "bbbbbbbb", "name": "Пётр Сергеевич"}, {"id": None, "name": None}]}
        memory = _Facts([_row("курил в санузле", f"face:{SMOKER}")])
        out = face_notes_mod.with_face_notes(context, memory)
        assert out["faces"] == [{"id": SMOKER, "name": None, "notes": ["курил в санузле"]},
                                {"id": "bbbbbbbb", "name": "Пётр Сергеевич"}, {"id": None, "name": None}]
        assert "notes" not in context["faces"][0], "снимок агрегатора не портим"

    def test_no_memory_or_a_failing_one_leaves_the_context_unchanged(self):
        context = {"faces": [{"id": SMOKER}]}
        assert face_notes_mod.with_face_notes(context, None) is context
        assert face_notes_mod.with_face_notes(context, _Facts([], fail=True))["faces"] == [{"id": SMOKER}]

    def test_the_deed_message_is_the_contract_with_the_face_owner(self):
        import json

        sent = []
        channel = face_notes_mod.DeedChannel(None, publish=sent.append, clock=lambda: 1797594825.12345)
        assert channel.send(SMOKER, "курил") is True
        assert json.loads(sent[0]) == {"person_id": SMOKER, "text": "курил", "ts": 1797594825.123}
        assert face_notes_mod.DEED_TOPIC == "/perception/face/deed"

    def test_a_failing_publish_is_not_a_failed_save(self):
        def broken(_data):
            raise RuntimeError("нет транспорта")

        assert face_notes_mod.DeedChannel(None, publish=broken).send(SMOKER, "курил") is False


# ---------------------------------------------------------------------------
# #3890 — hint при пустой выдаче на многословный запрос
# ---------------------------------------------------------------------------


def _node_with(turn=None):
    node = MagicMock()
    node.voice_memory = _FakeMemory()
    node._encounter_seam = None
    if turn:
        node.voice_memory.save_turn("user", turn, speaker_id="s1")
    return node


def _search(query, turn=None):
    return MemorySearchTool(_node_with(turn)).execute(query=query, speaker_id="s1")


def test_empty_multiword_query_gets_hint():
    res = _search("первое второе третье")
    assert res.success and res.data["total"] == 0
    assert "1–2 ключевыми" in res.data["hint"]


def test_empty_single_word_query_has_no_hint():
    res = _search("отсутствует")
    assert res.data["total"] == 0 and "hint" not in res.data


def test_short_words_are_not_significant():
    assert "hint" not in _search("и в на").data
    assert "hint" not in _search("и отсутствует").data


def test_nonempty_result_has_no_hint():
    res = _search("альфа бета", turn="альфа бета")
    assert res.data["total"] == 1 and "hint" not in res.data
