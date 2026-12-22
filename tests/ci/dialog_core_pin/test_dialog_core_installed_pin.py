"""Гард пина ядра гоняется отдельно и не зеленеет без установленного тега (#4932, #4891).

Файл лежит вне ``src/*/test`` и вне ``tests/unit``: штатный ``Unit Tests (ROS2 Humble)`` и
``Offline Unit Tests`` его не собирают. Джоб ``G: Dialog Core Pin Guard`` ставит тег из
Dockerfile в изолированный venv, экспортирует ``ROB_BOX_DIALOG_CORE_PREFIX`` и вызывает
``guard.py``. Без префикса проверка падает, а не пропускается — pytest.skip здесь нет.
"""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

import host_imports
import pytest
from host_imports import Ref
from reason_words import hard_key_reads, missing_in_pin

_GUARD = Path(__file__).resolve().parent / "guard.py"

_HOST_SOURCE = """
from rob_box_dialog.knowledge import WAKE, other as renamed
from rob_box_dialog import knowledge as kn
import rob_box_llm.client
import rob_box_music.source as src
from . import local
from rob_box_voice import helper


def lazy():
    from rob_box_core.speech import SpeechRequest

    return kn.LIMIT, src.REASON_WORDS, rob_box_llm.client.Client, SpeechRequest.field, helper.x, local.y
"""

# Маленький «пин»: модули с теми способами отдать имя, которые есть в ядре.
_PIN_FILES = {
    "rob_box_dialog/__init__.py": "from .turn import Turn\n__all__ = ['Turn', 'lazy_name']\n",
    "rob_box_dialog/knowledge.py": (
        "WAKE = ('робот',)\n"
        "try:\n    import json as _json\nexcept ImportError:\n    FALLBACK = 1\n"
        "if WAKE:\n    COND = 2\n"
    ),
    "rob_box_dialog/turn.py": "class Turn:\n    pass\n\n\ndef run():\n    pass\n",
    "rob_box_dialog/lazy.py": "def __getattr__(name):\n    raise AttributeError(name)\n",
    "rob_box_dialog/star.py": "from .turn import *\n",
    "rob_box_dialog/extended.py": "__all__ = []\n__all__.extend(['late'])\n__all__ += ['later']\n",
    "rob_box_dialog/sub/__init__.py": "",
}


def test_hard_reads_are_literals_not_get() -> None:
    """Обход собирает ``REASON_WORDS['ключ']`` и не принимает ``.get`` за жёсткое чтение."""
    reads = hard_key_reads()
    assert "no_lyrics_path" in reads
    joined = " ".join(site for sites in reads.values() for site in sites)
    assert "instrumental_order.py" in joined
    assert missing_in_pin({"no_lyrics_path"}, set()) == ["no_lyrics_path"]
    assert missing_in_pin({"no_lyrics_path"}, {"no_lyrics_path"}) == []


def test_hosts_come_from_pin_image_dockerfiles() -> None:
    """Хосты — пакеты, которые образы с пином копируют из ``src/``; пакеты ядра в список не попадают."""
    hosts = host_imports.host_packages()
    assert {"rob_box_voice", "rob_box_mcp_tools", "rob_box_telegram", "rob_box_supervisor"} <= set(hosts)
    # #4932 шаг 5: образы Main ставят ядро пином; teleop копирует себя с ``--chown`` - флаг хост не прячет.
    assert {"rob_box_perception", "rob_box_teleop", "rob_box_nav_common"} <= set(hosts)
    assert not set(hosts) & set(host_imports._CORE_TOPS)
    assert not [host for host in hosts if host.endswith("_msgs")], "IDL-пакеты - не хосты"


def test_workflow_runs_on_every_host_and_every_pin_dockerfile() -> None:
    """Джоб гарда идёт на правках каждого хоста и каждого Dockerfile образа с пином: и на PR, и на push."""
    workflow = (host_imports._REPO / ".github" / "workflows" / "G-Dialog-Core-Pin-Guard.yml").read_text(
        encoding="utf-8"
    )
    watched = [f'"src/{host}/**"' for host in host_imports.host_packages()]
    watched += [f'"{dockerfile}"' for dockerfile in host_imports._PIN_DOCKERFILES]
    assert {path: workflow.count(path) for path in watched} == {path: 2 for path in watched}


def test_file_references_cover_imports_aliases_and_dotted_names() -> None:
    """В счёт идут ``from … import``, ``import``, обращения через псевдоним и полным именем; чужое — нет."""
    refs = {(ref.module, ref.name) for ref in host_imports.file_references(_HOST_SOURCE, "host.py")}
    assert refs == {
        ("rob_box_dialog.knowledge", "WAKE"),
        ("rob_box_dialog.knowledge", "other"),
        ("rob_box_dialog", "knowledge"),
        ("rob_box_llm.client", ""),
        ("rob_box_music.source", ""),
        ("rob_box_core.speech", "SpeechRequest"),
        ("rob_box_dialog.knowledge", "LIMIT"),
        ("rob_box_music.source", "REASON_WORDS"),
        ("rob_box_llm.client", "Client"),
        ("rob_box_core.speech.SpeechRequest", "field"),
    }
    places = {ref.where for ref in host_imports.file_references(_HOST_SOURCE, "host.py")}
    assert "host.py:2" in places


def test_host_walk_reads_real_hosts_and_skips_their_tests() -> None:
    """Обход ``src/`` находит настоящие импорты ядра в хостах и не заходит в их тесты."""
    refs = host_imports.host_references()
    assert len(refs) > 100
    assert any(ref.where.startswith("src/rob_box_voice/") and ref.module.startswith("rob_box_dialog") for ref in refs)
    assert not [ref.where for ref in refs if "/test/" in ref.where or "/tests/" in ref.where]


def test_name_absent_from_pin_is_missing_and_open_modules_are_not(tmp_path: Path) -> None:
    """Имени или модуля в пине нет — расхождение. ``__all__``, подмодуль, ``__getattr__`` и ``import *`` — нет."""
    for name, source in _PIN_FILES.items():
        target = tmp_path / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(source, encoding="utf-8")
    present = [
        Ref("a.py:1", "rob_box_dialog.knowledge", "WAKE"),
        Ref("a.py:2", "rob_box_dialog.knowledge", "COND"),
        Ref("a.py:3", "rob_box_dialog.knowledge", "FALLBACK"),
        Ref("a.py:4", "rob_box_dialog", "Turn"),
        Ref("a.py:5", "rob_box_dialog", "lazy_name"),
        Ref("a.py:6", "rob_box_dialog", "knowledge"),
        Ref("a.py:7", "rob_box_dialog", "sub"),
        Ref("a.py:8", "rob_box_dialog.turn", ""),
        Ref("a.py:9", "rob_box_dialog.lazy", "anything"),
        Ref("a.py:10", "rob_box_dialog.star", "anything"),
        Ref("a.py:11", "rob_box_dialog.turn.Turn", "attribute"),
        Ref("a.py:12", "rob_box_dialog.extended", "late"),
        Ref("a.py:13", "rob_box_dialog.extended", "later"),
    ]
    absent = [
        Ref("b.py:1", "rob_box_dialog.knowledge", "count_numbers"),
        Ref("b.py:2", "rob_box_dialog.absent", ""),
        Ref("b.py:3", "rob_box_dialog.absent", "name"),
        Ref("b.py:4", "rob_box_llm", ""),
        Ref("b.py:5", "rob_box_dialog.turn.Missing", "attribute"),
    ]
    assert host_imports.missing_in_pin([*present, *absent], tmp_path) == sorted(absent)


def test_refusal_names_module_name_tag_and_place() -> None:
    """Строка отказа называет, что взял хост, тег пина и место в хосте."""
    lines = host_imports.refusal_lines(
        "v0.0.0",
        [
            Ref("src/host/a.py:3", "rob_box_dialog.knowledge", "count_numbers"),
            Ref("src/host/b.py:1", "rob_box_dialog.absent", ""),
        ],
    )
    assert lines == [
        "хост берёт из ядра rob_box_dialog.knowledge.count_numbers, в пине v0.0.0 этого нет (src/host/a.py:3)",
        "хост берёт из ядра модуль rob_box_dialog.absent, в пине v0.0.0 этого нет (src/host/b.py:1)",
    ]


def test_missing_prefix_fails_loud(monkeypatch: pytest.MonkeyPatch) -> None:
    """Без ``ROB_BOX_DIALOG_CORE_PREFIX`` гард падает и называет причину, а не пропускается."""
    monkeypatch.delenv("ROB_BOX_DIALOG_CORE_PREFIX", raising=False)
    got = subprocess.run(
        [sys.executable, str(_GUARD)],
        capture_output=True,
        text=True,
        env={k: v for k, v in os.environ.items() if k != "ROB_BOX_DIALOG_CORE_PREFIX"},
        timeout=30,
        check=False,
    )
    assert got.returncode != 0, got.stdout + got.stderr
    assert "нет ROB_BOX_DIALOG_CORE_PREFIX" in (got.stdout + got.stderr)


def test_src_on_pythonpath_is_detected_as_substitution() -> None:
    """Подсунутый ``src/`` детектится: проба падает и пишет «подмена»."""
    got = subprocess.run(
        [sys.executable, str(_GUARD), "--substitution"],
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
    )
    assert got.returncode == 0, got.stdout + got.stderr
    assert "SUBSTITUTION detected" in got.stdout
    assert "подмена" in (got.stdout + got.stderr)


def test_missing_reason_word_is_caught() -> None:
    """Синтетический ключ, которого в пине нет, красится и называет ключ с тегом.

    Без префикса тот же флаг падает с явной причиной, а не зеленеет: контроль
    не считается пройденным, пока пин не поставлен.
    """
    got = subprocess.run(
        [sys.executable, str(_GUARD), "--missing-key"],
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
    )
    blob = got.stdout + got.stderr
    if not os.environ.get("ROB_BOX_DIALOG_CORE_PREFIX"):
        assert got.returncode != 0, blob
        assert "нет ROB_BOX_DIALOG_CORE_PREFIX" in blob
        return
    assert got.returncode == 0, blob
    assert "MISSING_KEY detected" in got.stdout
    assert "монорепо читает ключ" in got.stdout
    assert "в пине" in got.stdout


def test_missing_host_import_is_caught() -> None:
    """Синтетические имя и модуль, которых в пине нет, красятся и называют место с тегом.

    Без префикса тот же флаг падает с явной причиной, а не зеленеет.
    """
    got = subprocess.run(
        [sys.executable, str(_GUARD), "--missing-import"],
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
    )
    blob = got.stdout + got.stderr
    if not os.environ.get("ROB_BOX_DIALOG_CORE_PREFIX"):
        assert got.returncode != 0, blob
        assert "нет ROB_BOX_DIALOG_CORE_PREFIX" in blob
        return
    assert got.returncode == 0, blob
    assert "MISSING_IMPORT detected 2" in got.stdout
    assert "хост берёт из ядра rob_box_dialog.knowledge.PIN_GUARD_SYNTHETIC_MISSING" in got.stdout
    assert "хост берёт из ядра модуль rob_box_dialog.pin_guard_synthetic_missing" in got.stdout
    assert "в пине" in got.stdout


def test_installed_pin_import_is_not_shadowed_by_src() -> None:
    """Чистый префикс с тегом из Dockerfile импортирует ядро из site-packages.

    Префикс готовит джоб (``ROB_BOX_DIALOG_CORE_PREFIX``). Без него тест падает —
    зелёный прогон на локальном ``src/`` этой проверкой не считается.
    """
    got = subprocess.run(
        [sys.executable, str(_GUARD)],
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
    )
    blob = got.stdout + got.stderr
    assert got.returncode == 0, blob
    assert "PIN_OK" in got.stdout
    assert "site-packages" in got.stdout
    assert "REASON_WORDS_OK" in got.stdout
    assert "HOST_IMPORTS_OK" in got.stdout
