#!/usr/bin/env python3
"""Сверка таблиц шлюза робота и роутера площадки: дошли ли до площадки службы и подписки робота (#5772).

После перезапуска шлюза, ворот площадки или обрыва линка площадка может остаться без объявлений робота: темы идут,
а руль и цель с мостика не работают (служба `/supervisor/execute` и действие Nav2 у площадки не видны). Шлюз при
этом считает, что всё отдал, и в его журнале может не быть ни строки. Сверка отвечает на один вопрос: что есть в
таблице шлюза и чего нет в таблице роутера площадки.

    # с машины, у которой есть ssh на Main Pi и на машину площадки
    python scripts/quest/site_tables_check.py --gateway-ssh ros2@<Main Pi> --site-ssh ros2@<площадка>

    # по снятым заранее таблицам: curl -s 'http://127.0.0.1:8001/@/*/router/queryable/**' > gateway.json (Main Pi)
    #                             curl -s 'http://127.0.0.1:8002/@/*/router/queryable/**' > site.json   (площадка)
    python scripts/quest/site_tables_check.py --kind queryable --gateway-file gateway.json --site-file site.json

Код выхода: 0 — у площадки есть всё, что есть у шлюза; 1 — чего-то нет (список по узлам); 2 — таблицы не прочитаны.
Только чтение: запросы REST к админке роутеров. Узлов ROS не создаёт, ничего не перезапускает.

НЕ ЗАПУСКАТЬ, ПОКА ИДУТ ПЕРЕЗАПУСКИ узлов робота, шлюза или выкатка: zenohd 1.10 под запросом таблиц во время
объявлений встаёт навсегда (eclipse-zenoh/zenoh#2581). 15.12.2026 так висел роутер площадки 19 минут (ADR-0178 §7.6).
Завис — `docker restart` роутера; на площадке это делает сторож (docs/runbooks/quest-site-probe.md, раздел 3.8).
"""

from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
from collections import Counter
from pathlib import Path

KINDS = ("queryable", "subscriber")
KIND_NAMES = {"queryable": "службы", "subscriber": "подписки"}
GATEWAY_REST = "http://127.0.0.1:8001"
SITE_REST = "http://127.0.0.1:8002"
SSH_OPTIONS = ("-o", "BatchMode=yes", "-o", "ConnectTimeout=15")
# Ключ службы параметров узла: robots/<робот>/<домен>/<узел>/<служба>/<тип>/<хеш>.
_ADMIN_KEY = re.compile(r"^@/[0-9a-f]+/router/(?P<kind>\w+)/(?P<key>.+)$")


class TableError(ValueError):
    """Таблицу роутера не удалось прочитать или разобрать."""


def parse_table(text: str, kind: str) -> dict[str, tuple[str, ...]]:
    """Ответ REST `/@/*/router/<kind>/**` -> ключ объявления -> роутеры-источники.

    Пустой ответ и ответ не по форме — ошибка, а не «таблица пуста»: пустая таблица площадки и есть та беда,
    которую ищет сверка, и путать её с неответившим роутером нельзя.
    """
    try:
        entries = json.loads(text)
    except ValueError as error:
        raise TableError(f"таблица {kind}: не JSON ({error})") from error
    if not isinstance(entries, list):
        raise TableError(f"таблица {kind}: ждал список записей, пришло {type(entries).__name__}")
    table: dict[str, tuple[str, ...]] = {}
    for entry in entries:
        match = _ADMIN_KEY.match(entry.get("key", "")) if isinstance(entry, dict) else None
        if match is None or match.group("kind") != kind:
            raise TableError(f"таблица {kind}: чужая запись {str(entry)[:120]}")
        value = entry.get("value")
        routers = value.get("routers", []) if isinstance(value, dict) else []
        table[match.group("key")] = tuple(sorted(routers))
    return table


def missing_at_site(gateway: dict[str, tuple[str, ...]], site: dict[str, tuple[str, ...]]) -> list[str]:
    """Объявления, которые шлюз знает, а роутер площадки — нет."""
    return sorted(set(gateway) - set(site))


def owner_of(key: str) -> str:
    """Чьё объявление: узел у службы, тема у подписки. Последние два участка ключа — тип и хеш."""
    parts = key.split("/")
    middle = parts[3:-2] if len(parts) > 5 else parts
    # У службы узла перед типом стоит её имя (get_parameters и т. п.): узел — всё до него.
    return "/".join(middle[:-1]) if len(middle) > 1 else "/".join(middle)


def report(kind: str, gateway: dict[str, tuple[str, ...]], site: dict[str, tuple[str, ...]]) -> tuple[int, str]:
    """Число пропавших объявлений и текст для оператора."""
    missing = missing_at_site(gateway, site)
    name = KIND_NAMES[kind]
    head = f"{name}: у шлюза {len(gateway)}, у площадки {len(site)}, нет у площадки {len(missing)}"
    if not missing:
        return 0, head
    lines = [head]
    owners = Counter(owner_of(key) for key in missing) if kind == "queryable" else None
    if owners is not None:
        for owner, count in sorted(owners.items(), key=lambda item: (-item[1], item[0])):
            lines.append(f"  {count:4d}  {owner}")
    else:
        lines.extend(f"        {key}" for key in missing)
    return len(missing), "\n".join(lines)


def _run(command: list[str], timeout: float) -> str:
    try:
        completed = subprocess.run(  # noqa: S603 — команда собрана из аргументов оператора, без оболочки
            command,
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=timeout,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as error:
        raise TableError(f"{' '.join(command[:3])} …: {error}") from error
    if completed.returncode != 0:
        raise TableError(f"{' '.join(command[:3])} …: код {completed.returncode}: {completed.stderr.strip()[-200:]}")
    return completed.stdout


def fetch(kind: str, rest: str, ssh_host: str | None, timeout: float = 30.0) -> str:
    """Таблица роутера по REST: с этой машины или через ssh с машины роутера (REST слушает петлевой адрес)."""
    url = f"{rest}/@/*/router/{kind}/**"
    if ssh_host is None:
        return _run(["curl", "-s", "-m", "10", url], timeout)
    return _run(["ssh", *SSH_OPTIONS, ssh_host, f"curl -s -m 10 '{url}'"], timeout)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--kind", choices=KINDS, action="append", help="что сверять; по умолчанию службы и подписки")
    parser.add_argument("--gateway-ssh", help="ssh-адрес платы со шлюзом (Main Pi)")
    parser.add_argument("--site-ssh", help="ssh-адрес машины площадки")
    parser.add_argument("--gateway-rest", default=GATEWAY_REST, help=f"REST шлюза, по умолчанию {GATEWAY_REST}")
    parser.add_argument("--site-rest", default=SITE_REST, help=f"REST роутера площадки, по умолчанию {SITE_REST}")
    parser.add_argument("--gateway-file", type=Path, help="снятая таблица шлюза (один --kind)")
    parser.add_argument("--site-file", type=Path, help="снятая таблица площадки (один --kind)")
    arguments = parser.parse_args(argv)

    kinds = tuple(arguments.kind or KINDS)
    from_files = arguments.gateway_file is not None or arguments.site_file is not None
    if from_files and (arguments.gateway_file is None or arguments.site_file is None or len(kinds) != 1):
        parser.error("с файлами нужны оба: --gateway-file и --site-file, и ровно один --kind")

    total = 0
    try:
        for kind in kinds:
            if from_files:
                gateway_text = arguments.gateway_file.read_text(encoding="utf-8")
                site_text = arguments.site_file.read_text(encoding="utf-8")
            else:
                gateway_text = fetch(kind, arguments.gateway_rest, arguments.gateway_ssh)
                site_text = fetch(kind, arguments.site_rest, arguments.site_ssh)
            gateway = parse_table(gateway_text, kind)
            if not gateway:
                raise TableError(f"таблица {kind} шлюза пуста: шлюз не видит робота, сверять не с чем")
            count, text = report(kind, gateway, parse_table(site_text, kind))
            total += count
            print(text)
    except (TableError, OSError) as error:
        print(f"ОШИБКА: {error}", file=sys.stderr)
        return 2
    if total:
        print(
            "\nПлощадка не видит часть объявлений робота. Лечение: docs/runbooks/quest-site-probe.md, раздел 3.8.",
            file=sys.stderr,
        )
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
