"""Журнал каждого контейнера ограничен по размеру (#4375).

Драйвер json-file без ``max-size`` пишет в один файл, пока контейнер не пересоздадут. До этой настройки
журналы обнулял только деплой. Замер 09.12.2026: на сборочной машине журналы трёх контейнеров заняли 24 ГБ
при диске, занятом на 99 %; на Vision Pi во время сеанса стенда два контейнера писали по 16 МБ за 10 минут.
У робота вне сети деплои редкие — диск платы рос бы без предела.

Тест читает пять compose-файлов как YAML: считаются и сервисы под ``profiles``, которые ``compose config``
без профиля не показывает.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
# Стеки с долгоживущими контейнерами: три платы робота и два стека сборочной машины.
STACKS = ("main", "vision", "sound", "build", "monitoring")
# Потолок на один контейнер: max-size x max-file.
PER_CONTAINER_LIMIT = 256 * 1024**2
UNITS = {"k": 1024, "m": 1024**2, "g": 1024**3}


def _services(stack: str) -> dict:
    compose = yaml.safe_load((REPO / "docker" / stack / "docker-compose.yaml").read_text(encoding="utf-8"))
    return compose["services"]


def _size(text: str) -> int:
    found = re.fullmatch(r"(\d+)([kmg])", str(text).strip().lower())
    assert found, f"max-size {text!r}: ожидалось число с k, m или g"
    return int(found.group(1)) * UNITS[found.group(2)]


def _why_unbounded(service: dict) -> str | None:
    """Причина, по которой журнал сервиса не ограничен; None — ограничен."""
    logging = service.get("logging")
    if not isinstance(logging, dict):
        return "нет ключа logging (метка logging: promtail в labels — не настройка журнала)"
    if logging.get("driver") != "json-file":
        return f"драйвер {logging.get('driver')!r}, а предел проверен только для json-file"
    options = logging.get("options") or {}
    if "max-size" not in options or "max-file" not in options:
        return f"нет max-size или max-file: {options}"
    total = _size(options["max-size"]) * int(options["max-file"])
    if total > PER_CONTAINER_LIMIT:
        return f"max-size x max-file = {total // 1024**2} МБ, больше {PER_CONTAINER_LIMIT // 1024**2} МБ"
    return None


def test_every_long_running_stack_is_checked() -> None:
    """Новый стек ``docker/<имя>/docker-compose.yaml`` попадает под проверку, а не мимо неё."""
    found = sorted(path.parent.name for path in (REPO / "docker").glob("*/docker-compose.yaml"))
    assert found == sorted(STACKS), f"список STACKS в этом тесте разошёлся с каталогами docker/: {found}"


@pytest.mark.parametrize("stack", STACKS)
def test_every_service_has_a_bounded_log(stack: str) -> None:
    services = _services(stack)
    assert services, f"docker/{stack}: сервисов нет"
    unbounded = {name: why for name, service in services.items() if (why := _why_unbounded(service))}
    assert not unbounded, (
        f"docker/{stack}/docker-compose.yaml: журнал растёт без предела у {sorted(unbounded)}: {unbounded}. "
        "Добавьте сервису строку `logging: *container-logs`"
    )


def test_all_stacks_share_one_limit() -> None:
    """Один предел на все стеки: иначе про каждый контейнер пришлось бы помнить свой."""
    seen = {
        (stack, name): (service["logging"]["options"]["max-size"], str(service["logging"]["options"]["max-file"]))
        for stack in STACKS
        for name, service in _services(stack).items()
        if _why_unbounded(service) is None
    }
    assert len(set(seen.values())) == 1, f"пределы журналов разные: {sorted(set(seen.values()))}"
