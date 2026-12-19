#!/usr/bin/env python3
"""Собирает конфиг шлюза «робот — площадка» из белого списка (ADR-0178 §2.5).

Вход:  docker/main/config/site_gateway/whitelist.yaml
       docker/main/config/site_gateway/zenoh_site_gateway.template.json5
Выход: docker/main/config/site_gateway/zenoh_site_gateway.json5

    python scripts/quest/render_site_gateway.py --write    записать конфиг
    python scripts/quest/render_site_gateway.py --check    код 1, если конфиг в репозитории не равен сборке

Ключ темы ROS на проводе zenoh: robots/<ROBOT_ID>/<домен>/<тема>/<тип>/<хеш>. Правило для темы /a/b —
robots/*/<домен>/a/b/*/*: ровно тема, без вложенных тем. Знаки * и ** не покрывают участки ключа, которые
начинаются с «@» (@ros2_lv — граф ROS, @adv — история и добор темы): такие ключи правила называют явно.

Байтовые буферы (#6302). На Lyrical rmw_zenoh шлёт сообщения с полем uint8[] (звук AudioData, сжатый кадр
CompressedImage) не по ключу темы, а по ключу с участком буфера после хеша: …/<тип>/<хеш>/_buf_cpu. Правило …/*/*
такой ключ не покрывает — на один участок длиннее. Темы раздела byte_buffers белого списка получают в правилах оба
ключа. На Humble второго ключа нет, и лишнее правило ничего не пропускает.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[2]
CONFIG_DIR = REPO / "docker" / "main" / "config" / "site_gateway"
WHITELIST = CONFIG_DIR / "whitelist.yaml"
TEMPLATE = CONFIG_DIR / "zenoh_site_gateway.template.json5"
OUTPUT = CONFIG_DIR / "zenoh_site_gateway.json5"
MARKER = "  // @@ACCESS_CONTROL@@\n"
HEADER = (
    "// СОБРАНО scripts/quest/render_site_gateway.py из whitelist.yaml и zenoh_site_gateway.template.json5.\n"
    "// Руками не править: python scripts/quest/render_site_gateway.py --write\n"
)

TOPIC_CLASSES = ("to_robot", "from_robot", "from_robot_latched", "from_robot_latched_no_history")
# Участок ключа после хеша типа, которым rmw_zenoh Lyrical отмечает сообщение с байтовым буфером в памяти процессора.
# Другие буферы (память ускорителя) шлюз не пропускает: их правило не называет.
BUFFER_CHUNK = "_buf_cpu"
# Разделы, темам которых ключ буфера разрешён: темы без истории.
BUFFER_CLASSES = ("to_robot", "from_robot")
CALL_CLASSES = ("services", "actions")
ALL_MESSAGES = (
    "put", "delete", "declare_subscriber", "query", "declare_queryable", "reply",
    "liveliness_token", "declare_liveliness_subscriber", "liveliness_query",
)  # fmt: skip


class WhitelistError(ValueError):
    """Белый список нельзя превратить в правила."""


def load_whitelist(path: Path = WHITELIST) -> dict:
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or data.get("version") != 1:
        raise WhitelistError(f"{path}: нужен словарь с version: 1")
    if not isinstance(data.get("domain_id"), int) or data["domain_id"] < 0:
        raise WhitelistError(f"{path}: domain_id — целое число от 0")
    seen: dict[str, str] = {}
    for section in TOPIC_CLASSES + CALL_CLASSES:
        names = data.get(section)
        if not isinstance(names, list):
            raise WhitelistError(f"{path}: раздел {section} — список имён (пустой список допустим)")
        for name in names:
            if not _is_ros_name(name):
                raise WhitelistError(f"{path}: {section}: {name!r} — не полное имя ROS (/a/b, без * и @)")
            if name in seen:
                raise WhitelistError(f"{path}: {name} назван дважды: {seen[name]} и {section}")
            seen[name] = section
    buffers = data.setdefault("byte_buffers", [])
    if not isinstance(buffers, list):
        raise WhitelistError(f"{path}: byte_buffers — список имён тем (пустой список допустим)")
    for name in buffers:
        if seen.get(name) not in BUFFER_CLASSES:
            raise WhitelistError(
                f"{path}: byte_buffers: {name!r} — нужна тема из разделов {', '.join(BUFFER_CLASSES)}: "
                "ключ истории «защёлкнутой» темы с байтовым буфером на Lyrical не проверен"
            )
        if buffers.count(name) > 1:
            raise WhitelistError(f"{path}: byte_buffers: {name} назван дважды")
    code_names = data.get("code_names", {})
    if not isinstance(code_names, dict):
        raise WhitelistError(f"{path}: code_names — словарь «выражение в коде: имя ROS»")
    for expression, name in code_names.items():
        if name not in seen:
            raise WhitelistError(f"{path}: code_names: {expression} -> {name}, а {name} нет ни в одном разделе")
    return data


def _is_ros_name(name: object) -> bool:
    if not isinstance(name, str) or not name.startswith("/") or name.endswith("/"):
        return False
    chunks = name[1:].split("/")
    return all(chunk and not set(chunk) & set("*$@#? \t") for chunk in chunks)


def topic_key(domain_id: int, name: str) -> str:
    """Ключ одной темы или сервиса: имя, тип, хеш."""
    return f"robots/*/{domain_id}/{name.lstrip('/')}/*/*"


def buffer_key(domain_id: int, name: str) -> str:
    """Ключ той же темы для сообщений с байтовым буфером (Lyrical): имя, тип, хеш, участок буфера."""
    return f"{topic_key(domain_id, name)}/{BUFFER_CHUNK}"


def topic_keys(whitelist: dict, name: str) -> list[str]:
    """Все ключи данных темы: ключ темы и, для темы с байтовым буфером, ключ буфера следом."""
    domain = whitelist["domain_id"]
    keys = [topic_key(domain, name)]
    if name in whitelist.get("byte_buffers", ()):
        keys.append(buffer_key(domain, name))
    return keys


def action_key(domain_id: int, name: str) -> str:
    """Ключи действия: сервисы send_goal, cancel_goal, get_result и темы feedback, status."""
    return f"robots/*/{domain_id}/{name.lstrip('/')}/_action/**"


def history_key(domain_id: int, name: str) -> str:
    """Ключи истории «защёлкнутой» темы: кэш издателя и метки подписчика."""
    return f"robots/*/{domain_id}/{name.lstrip('/')}/*/*/@adv/**"


def site_rules(whitelist: dict) -> list[dict]:
    """Правила линка к площадке. Правило с пустым списком ключей не создаётся."""
    domain = whitelist["domain_id"]
    topics = {
        section: [key for name in whitelist[section] for key in topic_keys(whitelist, name)] for section in TOPIC_CLASSES
    }
    services = [topic_key(domain, name) for name in whitelist["services"]]
    actions = [action_key(domain, name) for name in whitelist["actions"]]
    history = [history_key(domain, name) for name in whitelist["from_robot_latched"]]
    rules = [
        {
            "id": "site-declarations",
            "comment": "Объявления подписчиков и обработчиков запросов.",
            "messages": ["declare_subscriber", "declare_queryable"],
            "flows": ["ingress", "egress"],
            "keys": ["**"],
        },
        {
            "id": "site-graph",
            "comment": "Граф ROS: токены узлов, тем и сервисов. Площадка видит имена, данные — по правилам ниже.",
            "messages": ["liveliness_token", "declare_liveliness_subscriber", "liveliness_query"],
            "flows": ["ingress", "egress"],
            "keys": ["**/@ros2_lv/**"],
        },
        {
            "id": "site-sends",
            "comment": "Темы с площадки на робота.",
            "messages": ["put", "delete"],
            "flows": ["ingress"],
            "keys": topics["to_robot"],
        },
        {
            "id": "site-receives",
            "comment": "Темы с робота на площадку; ход и состояние действий.",
            "messages": ["put", "delete"],
            "flows": ["egress"],
            "keys": topics["from_robot"]
            + topics["from_robot_latched"]
            + topics["from_robot_latched_no_history"]
            + actions,
        },
        {
            "id": "site-calls",
            "comment": "Вызовы сервисов и действий с площадки. К темам запросов нет: добора пропущенного у площадки нет.",
            "messages": ["query"],
            "flows": ["ingress"],
            "keys": services + actions,
        },
        {
            "id": "site-gets-replies",
            "comment": "Ответы сервисов и действий; ответ с историей «защёлкнутой» темы несёт ключ самой темы.",
            "messages": ["reply"],
            "flows": ["egress"],
            "keys": services + actions + topics["from_robot_latched"],
        },
        {
            "id": "site-history-asks",
            "comment": "История «защёлкнутых» тем: площадка ищет кэш издателя и спрашивает последнее значение.",
            "messages": [
                "declare_subscriber",
                "declare_liveliness_subscriber",
                "liveliness_query",
                "liveliness_token",
                "query",
            ],
            "flows": ["ingress"],
            "keys": history,
        },
        {
            "id": "site-history-answers",
            "comment": "История «защёлкнутых» тем: робот объявляет кэш издателя и отвечает.",
            "messages": ["declare_queryable", "liveliness_token", "put", "reply"],
            "flows": ["egress"],
            "keys": history,
        },
    ]
    return [rule for rule in rules if rule["keys"]]


def _quoted(items: list[str] | tuple[str, ...]) -> str:
    return ", ".join(f'"{item}"' for item in items)


def _rule_text(rule: dict) -> str:
    lines = [f"      // {rule['comment']}", f"      {{ id: \"{rule['id']}\", messages: [{_quoted(rule['messages'])}],"]
    lines.append(f"        flows: [{_quoted(rule['flows'])}], permission: \"allow\",")
    if len(rule["keys"]) == 1:
        lines.append(f"        key_exprs: [{_quoted(rule['keys'])}] }},")
    else:
        lines.append("        key_exprs: [")
        lines.extend(f'          "{key}",' for key in rule["keys"])
        lines.append("        ] },")
    return "\n".join(lines)


def access_control_block(whitelist: dict) -> str:
    rules = site_rules(whitelist)
    inside = {
        "id": "inside-all",
        "comment": "Линк к роутеру платы: всё названное. Участки ключа с «@» знаки * и ** не покрывают.",
        "messages": list(ALL_MESSAGES),
        "flows": ["ingress", "egress"],
        "keys": ["**", "**/@ros2_lv/**", "**/@adv/**"],
    }
    body = "\n".join(_rule_text(rule) for rule in [inside] + rules)
    return (
        "  // Правила доступа (ADR-0178 §2.5). Блок собран из whitelist.yaml. Запрет по умолчанию: в zenoh явный\n"
        "  // запрет сильнее явного разрешения, поэтому белый список строится только так.\n"
        "  access_control: {\n"
        "    enabled: true,\n"
        '    default_permission: "deny",\n'
        "    rules: [\n"
        f"{body}\n"
        "    ],\n"
        "    // Субъект — протокол линка: tcp — роутер платы, ws — площадка.\n"
        "    subjects: [\n"
        '      { id: "board", link_protocols: ["tcp"] },\n'
        '      { id: "site", link_protocols: ["ws"] },\n'
        "    ],\n"
        "    policies: [\n"
        '      { id: "board-all", rules: ["inside-all"], subjects: ["board"] },\n'
        f'      {{ id: "site-whitelist", rules: [{_quoted([rule["id"] for rule in rules])}], subjects: ["site"] }},\n'
        "    ],\n"
        "  },\n"
    )


def render(template_text: str, whitelist: dict) -> str:
    if template_text.count(MARKER) != 1:
        raise WhitelistError(f"в шаблоне должна быть ровно одна строка-метка: {MARKER.strip()}")
    return HEADER + template_text.replace(MARKER, access_control_block(whitelist))


def main(arguments: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--write", action="store_true", help="записать конфиг шлюза")
    mode.add_argument("--check", action="store_true", help="сверить конфиг в репозитории со сборкой")
    options = parser.parse_args(arguments)
    try:
        rendered = render(TEMPLATE.read_text(encoding="utf-8"), load_whitelist())
    except WhitelistError as error:
        print(f"render_site_gateway: {error}", file=sys.stderr)
        return 2
    if options.write:
        OUTPUT.write_text(rendered, encoding="utf-8", newline="\n")
        print(f"Записано: {OUTPUT.relative_to(REPO).as_posix()}")
        return 0
    current = OUTPUT.read_text(encoding="utf-8").replace("\r\n", "\n") if OUTPUT.is_file() else ""
    if current != rendered:
        print(
            f"{OUTPUT.relative_to(REPO).as_posix()} не равен сборке из whitelist.yaml. "
            "Запусти: python scripts/quest/render_site_gateway.py --write",
            file=sys.stderr,
        )
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
