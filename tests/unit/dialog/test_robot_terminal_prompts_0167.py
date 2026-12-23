"""Промпты чата Telegram и ТАРС робота = основа ядра + профиль робота (ADR-0167 Ш1б-4).

Основы без имён - данные пакета ядра (``rob_box_dialog/prompts/telegram.txt``, ``operator.txt``), имя продукта -
``name`` профиля робота, персона ТАРС - ``docker/sound/config/operator_persona.txt``. Текст основы живёт в одном месте -
в ядре: копии «байт в байт», с которыми сверялся переезд 09.11, убраны. Из-за них правка основы краснела в CI ядра, пока
эталон не сменят у робота, а у робота - пока не сменят пин (rob_box_project#3868). Здесь проверяется то, что даёт робот:
имя и персона стоят на своих местах, мест без подстановки не осталось, хосты строят промпт этими функциями.
"""

from __future__ import annotations

import ast
import sys
from pathlib import Path

import pytest

from rob_box_dialog.profile import load_profile
from rob_box_dialog.prompts import NAME_SLOT, SLOTS, operator_base, operator_rules, telegram_base, telegram_prompt

REPO = Path(__file__).resolve().parents[3]
CONFIG = REPO / "docker" / "sound" / "config"
DIALOG_NODE = REPO / "src" / "rob_box_voice" / "rob_box_voice" / "dialog_node.py"
OPERATOR_TURNS = REPO / "src" / "rob_box_supervisor" / "rob_box_supervisor" / "operator_turns.py"
SUPERVISOR_NODE = REPO / "src" / "rob_box_supervisor" / "rob_box_supervisor" / "supervisor_node.py"
#: YAML узла — только у робота (#6302: копий в пакете нет).
YAMLS = (CONFIG / "voice_assistant" / "dialog_node.yaml",)

pytestmark = pytest.mark.skipif(not (CONFIG / "assistant.yaml").is_file(), reason="нет docker/ (без профиля робота)")


def _profile():
    return load_profile(CONFIG)


def test_robot_telegram_prompt_is_the_core_base_with_the_robot_name():
    prompt = telegram_prompt(_profile().name)
    assert prompt.startswith("You are РОББОКС's assistant in a Telegram chat")
    assert NAME_SLOT not in prompt
    assert prompt.count("РОББОКС") == telegram_base().count(NAME_SLOT)


def test_robot_operator_rules_are_the_core_base_with_the_tars_persona():
    persona = _profile().operator_persona
    rules = operator_rules(persona)
    assert rules.startswith(persona.identity + "\n\n") and rules.endswith("\n\n" + persona.character)
    assert not any(slot in rules for slot in SLOTS)


def test_full_prompts_are_built_on_the_same_rules():
    """Мост дописывает правила знания к промпту чата, хост ТАРС - раздел инструментов к правилам."""
    ports = pytest.importorskip("rob_box_dialog_host.dialog_v2_ports", reason="мосту нужен rob_box_llm")
    prompt = telegram_prompt(_profile().name)
    assert ports.system_prompt(prompt, "telegram").startswith(prompt + "\n\n")
    # Хост ТАРС - пакет робота в этом репо. Без явного пути тест шёл или пропускался по тому, положил ли путь
    # тест из другого файла раньше (в доле CI проходил, один - пропускался).
    supervisor = str(REPO / "src" / "rob_box_supervisor")
    if (REPO / "src" / "rob_box_supervisor").is_dir() and supervisor not in sys.path:
        sys.path.insert(0, supervisor)
    op = pytest.importorskip("rob_box_supervisor.operator_prompt", reason="нужен rob_box_supervisor")
    rules = operator_rules(_profile().operator_persona)
    assert op.operator_prompt(rules).startswith(rules + "\n\n" + op.TOOLS_HEADER)


def test_names_live_only_in_the_robot_profile():
    assert "РОББОКС" not in telegram_base() and "ТАРС" not in operator_base()
    profile = _profile()
    assert profile.name == "РОББОКС"
    assert "ТАРС" in profile.operator_persona.identity


def test_old_prompt_files_and_params_are_gone():
    """Две реализации не держим: файлов промптов у хостов и параметров, которые на них указывали, больше нет."""
    assert not (REPO / "src" / "rob_box_voice" / "prompts" / "telegram_chat_prompt.txt").exists()
    assert not (REPO / "src" / "rob_box_supervisor" / "prompts" / "operator_system_prompt.txt").exists()
    for yaml_file in YAMLS:
        assert "telegram_system_prompt_file" not in yaml_file.read_text(encoding="utf-8"), yaml_file
    for host in (DIALOG_NODE, SUPERVISOR_NODE):
        text = host.read_text(encoding="utf-8-sig")
        assert "telegram_chat_prompt" not in text and "operator_system_prompt" not in text, host


def _calls(path: Path):
    return [n for n in ast.walk(ast.parse(path.read_text(encoding="utf-8-sig"))) if isinstance(n, ast.Call)]


def test_hosts_build_the_prompts_from_the_profile():
    telegram = [ast.unparse(n.args[0]) for n in _calls(DIALOG_NODE) if ast.unparse(n.func) == "telegram_prompt"]
    assert telegram == ["node.product_profile.name"]
    operator = [ast.unparse(n.args[0]) for n in _calls(OPERATOR_TURNS) if ast.unparse(n.func) == "operator_rules"]
    assert operator == ["profile.operator_persona"]
    assert not [n for n in _calls(OPERATOR_TURNS) if ast.unparse(n.func) == "load_system_prompt"]
