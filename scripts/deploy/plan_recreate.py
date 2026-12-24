#!/usr/bin/env python3
"""Какие контейнеры роли выкатка пересоздаёт, если пересоздавать только изменившиеся.

Зачем. Выкатка снимала и поднимала заново весь стек каждой платы (`compose down` + `up --force-recreate`):
17.12.2026 из 15 образов между двумя сборками менялись 2, а перезапускались все 36 контейнеров трёх плат —
`rtabmap` (после перезапуска локализация прыгает, #5882), лидар, моторы, роутеры zenoh. Причина, по которой
даже `docker compose up -d` пересоздал бы всё: каждая сборка даёт всем образам новый тег `dev-<коммит>`,
и строка образа в настройках сервиса меняется, хотя сам образ (его ID) тот же.

Что делает. Запуск на плате, из каталога compose-проекта (`docker/<роль>`), в окружении выкатки
(IMAGE_TAG, SERVICE_IMAGE_PREFIX и *_TAG из .image-versions уже экспортированы):

    plan_recreate.py env [--restore-tags] [--pull-missing] [--max-age-hours 24]

Печатает строки для `eval` в оболочке выкатки:

    export VOICE_ASSISTANT_TAG=dev-17ba18e    образ под новым тегом тот же, что у работающего контейнера
                                              (ID совпал или совпало содержимое — ниже): переменной
                                              возвращается прежний тег, и `compose up -d` контейнер не трогает;
    export ROBBOX_FORCE_RECREATE='nav2 …'     пересоздать принудительно: файлы из git под bind-томами
                                              сервиса внутри репозитория новее контейнера (содержимое
                                              томов compose не видит) или процесс контейнера работает
                                              дольше --max-age-hours. Оба правила меряют от последнего
                                              старта контейнера (`State.StartedAt`), а не от создания;
    # …                                       отчёт: что и почему.

Остальное решает сам `docker compose up -d`: сменился образ или настройки сервиса — пересоздаёт, нет —
оставляет. Сверка идёт с запущенными контейнерами, а не с прежним чекаутом: стенд HIL и ручные опыты
пересоздают контейнеры мимо выкатки.

Тот же образ — это тот же ID или то же содержимое: список слоёв (`RootFS.Layers`), настройки запуска (`Config`:
Env, Cmd, Entrypoint, WorkingDir, Labels…), ОС и архитектура. Время сборки в историю образа (`history[*].created`) и в
`created` в сверку не входит. Сборка из кеша может переписать время у записи истории с пустым слоем, и ID образа
сменится при тех же слоях: `telegram-bot` между наборами `test-0f996a7` и `test-f067df2` (20.12.2026) отличался
одним `history[53].created`, и выкатка с `restart_scope=changed` пересоздала его зря, оборвав связь через бота.

--restore-tags: если прежнего тега на плате нет (уборка образов его сняла), ставит его на тот же образ —
иначе `compose up --pull never` не найдёт образ по строке. Если образ набора — близнец работающего (содержимое то
же, ID другой), переставляет тег набора на работающий образ. Близнеца никто не запускает: уборка образов удаляла
его вместе с тегом набора, и проверке набора нечего было сличить — «образы Main с разных коммитов» при верной
выкатке (набор №15, 24.12.2026, `ros2-control`).

--pull-missing: у работающего сервиса с пином тега образа под новой строкой на плате нет — скачать его
(`docker pull`) до сверки. Так бывает у сервисов профилей, которые preflight выкатки не тянет: sensor-bridge
(профиль sensors) на Sound. Без образа ID сверить не с чем, и план пересоздавал контейнер, хотя образ тот же
(выкатка №46, 17.12.2026). Не скачался — сверка как без флага: compose пересоздаст.

Без этих двух флагов скрипт ничего не меняет на плате.

Код возврата: 0 — план напечатан; 1 — план составить не удалось (выкатка тогда перезапускает всё, как раньше).
"""

from __future__ import annotations

import argparse
import fnmatch
import hashlib
import json
import os
import re
import subprocess
import sys
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path

#: Значение тега и имя сервиса попадают в `eval` оболочки — только безопасные символы.
TAG_VALUE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$")
SERVICE_NAME = re.compile(r"^[a-z0-9][a-z0-9_.-]*$")
VAR_REFERENCE = re.compile(r"\$\{([A-Z][A-Z0-9_]*)")
#: Общий тег канала, а не пин сервиса: по нему тег не сохраняется.
CHANNEL_VAR = "IMAGE_TAG"
#: Роутер zenoh платы (`zenoh-router` на Main, `zenoh-router` в проектах vision/sound — имя сервиса то же).
ROUTER_PREFIX = "zenoh-router"
#: Службы, которых правило возраста не касается: пересоздаются, когда сменились образ, настройки compose или файлы
#: под их томами.
#:   `rtabmap`: суточный перезапуск ему ничего не даёт, а на ходу рвёт локализацию и вместе с ней поездку
#:   (`vector`, 18.12.2026, #5882).
#:   Остальная цепочка езды Main: по возрасту служба пересоздаётся одна, пока соседи работают. Выкатка №100
#:   (19.12.2026) так пересоздала `ros2-control` и `lslidar` под живыми rtabmap и nav2: 10 с ошибок TF, прогон
#:   красный (#6339); на ходу это сбой поездки. Имена — службы `docker/main/docker-compose.yaml` (тест сверяет).
AGE_EXEMPT = frozenset(
    {
        "rtabmap",
        "nav2",
        "ros2-control",
        "lslidar",
        "imu-filter",
        "robot-state-publisher",
        "twist-mux",
        "proximity-guard",
        "followpath-watchdog",
    }
)
DEFAULT_MAX_AGE_HOURS = 24.0
#: Файл рядом с compose: какие файлы из git под томами служб не повод их пересоздавать (стек их не читает).
IGNORE_FILE = ".recreate-ignore"
#: Сколько ждать скачивания одного образа. Тот же образ под новым тегом — секунды (слои уже на плате);
#: новый образ compose всё равно скачал бы позже, время выкатки от этого не растёт.
PULL_TIMEOUT_S = 600.0
#: Поля `Config` образа, которые не про запуск: у образов старого builder в них попадали ID родителя и имя хоста
#: сборки. В содержимое для сверки не идут.
CONFIG_VOLATILE = ("Image", "Hostname", "Domainname")


class PlanError(Exception):
    """План составить нельзя — выкатка перезапускает стек целиком."""


@dataclass
class Container:
    service: str
    name: str
    config_image: str
    image_id: str
    created: datetime
    running: bool
    #: последний старт (`State.StartedAt`); None — docker его не дал (ни разу не запускался или не разобрано)
    started: datetime | None = None


def last_start(container: Container) -> datetime:
    """С какого момента работает процесс контейнера: последний старт, а не создание.

    `hil.sh off` возвращает `ros2-control`, `lslidar` (Main) и `oak-d` (Vision) командой `docker start` тех же
    контейнеров: `Created` у них прежний, суточной давности, а процесс только что запущен и файлы томов прочитал
    заново. По `Created` выкатка №100 (19.12.2026) через полчаса после стенда пересоздала их «по возрасту» —
    одометрию и лидар под живыми rtabmap и nav2 (10 с ошибок TF, прогон выкатки красный). Старт раньше создания
    не бывает; если docker такое отдал — меряем от создания, как раньше.
    """
    if container.started is not None and container.started >= container.created:
        return container.started
    return container.created


@dataclass
class State:
    """Всё, что план читает с платы. Собирает `collect()`, тесты строят сами."""

    project: str
    #: сервис → строка образа после подстановки переменных (окружение выкатки)
    images: dict[str, str]
    #: сервис → строка образа без подстановки (`docker compose config --no-interpolate`)
    raw_images: dict[str, str]
    #: сервис → абсолютные пути источников bind-томов
    bind_sources: dict[str, list[str]]
    containers: dict[str, Container]
    #: строка образа → ID образа на плате (None — образа нет)
    image_ids: dict[str, str | None]
    #: путь файла из git → время изменения (UTC)
    tracked_mtimes: dict[str, datetime] = field(default_factory=dict)
    #: ID образа → отпечаток содержимого (`content_key`); нет ID — сверка только по ID
    image_contents: dict[str, str] = field(default_factory=dict)

    def same_image(self, desired_id: str | None, running_id: str) -> bool:
        """Образ под новой строкой тот же, что у работающего контейнера: тот же ID или то же содержимое."""
        if desired_id is None:
            return False
        if desired_id == running_id:
            return True
        desired_key = self.image_contents.get(desired_id)
        return desired_key is not None and desired_key == self.image_contents.get(running_id)


@dataclass
class Plan:
    keep: dict[str, str] = field(default_factory=dict)
    force: dict[str, list[str]] = field(default_factory=dict)
    notes: list[str] = field(default_factory=list)
    #: (образ, снятый прежний тег) — вернуть тег, на котором остаётся сервис
    restore: list[tuple[str, str]] = field(default_factory=list)
    #: (ID работающего образа, строка образа набора) — под строкой набора лежит близнец с другим ID
    retag: list[tuple[str, str]] = field(default_factory=list)


def pin_variable(raw_image: str) -> str | None:
    """Переменная-пин сервиса: единственная `*_TAG`, кроме IMAGE_TAG, и её выражение `${…}` стоит в конце строки.

    `${SERVICE_IMAGE_PREFIX:-…}:nav2-${ROS_DISTRO:-lyrical}-${NAV2_TAG:-${IMAGE_TAG}}` → NAV2_TAG.
    """
    names = [name for name in VAR_REFERENCE.findall(raw_image) if name.endswith("_TAG") and name != CHANNEL_VAR]
    if len(set(names)) != 1:
        return None
    name = names[0]
    start = raw_image.rfind("${" + name)
    depth = 0
    for index in range(start, len(raw_image)):
        if raw_image.startswith("${", index):
            depth += 1
        elif raw_image[index] == "}":
            depth -= 1
            if depth == 0:
                return name if index == len(raw_image) - 1 else None
    return None


def plan_for(state: State, env: dict[str, str], now: datetime, max_age_hours: float) -> Plan:
    plan = Plan()
    users: dict[str, list[str]] = {}
    for service, raw in sorted(state.raw_images.items()):
        name = pin_variable(raw)
        if name:
            users.setdefault(name, []).append(service)

    for name, services in sorted(users.items()):
        new_value = env.get(name, "")
        running = [service for service in services if service in state.containers and state.containers[service].running]
        if not new_value or not running:
            continue
        old_values: set[str] = set()
        reason = ""
        for service in running:
            container = state.containers[service]
            desired = state.images.get(service, "")
            if not desired.endswith(new_value):
                reason = f"{service}: строка образа {desired!r} не кончается тегом {new_value!r}"
                break
            prefix = desired[: len(desired) - len(new_value)]
            if not container.config_image.startswith(prefix):
                reason = f"{service}: у контейнера образ другого имени ({container.config_image})"
                break
            old_value = container.config_image[len(prefix) :]
            desired_id = state.image_ids.get(desired)
            if old_value != new_value and not state.same_image(desired_id, container.image_id):
                reason = f"образ сменился ({old_value} → {new_value})"
                break
            if old_value != new_value and desired_id != container.image_id:
                plan.notes.append(
                    f"{service}: ID образа под {new_value} другой ({_short(desired_id)} против"
                    f" {_short(container.image_id)}), содержимое то же — время сборки не в счёт"
                )
            old_values.add(old_value)
        else:
            if len(old_values) == 1 and new_value not in old_values:
                old_value = old_values.pop()
                if TAG_VALUE.fullmatch(old_value):
                    plan.keep[name] = old_value
                    plan.notes.append(
                        f"тег {name}={old_value} остаётся: под {new_value} тот же образ — {', '.join(running)}"
                    )
                    for service in running:
                        _plan_tags(plan, state, service)
                    continue
                reason = f"прежний тег {old_value!r} не похож на тег"
            elif len(old_values) > 1:
                reason = f"у контейнеров разные теги ({', '.join(sorted(old_values))})"
            else:
                continue
        plan.notes.append(f"{name}: {reason} — compose пересоздаст {', '.join(running)}")

    max_age_seconds = max_age_hours * 3600
    for service, container in sorted(state.containers.items()):
        if not container.running:
            continue
        reasons = []
        since = last_start(container)
        newer = sorted(
            path
            for path, mtime in state.tracked_mtimes.items()
            if mtime > since and _under_any(path, state.bind_sources.get(service, []))
        )
        if newer:
            shown = ", ".join(newer[:3]) + (f" и ещё {len(newer) - 3}" if len(newer) > 3 else "")
            reasons.append(f"файлы томов новее контейнера: {shown}")
        age = (now - since).total_seconds()
        # Роутер zenoh платы по возрасту не пересоздаётся: за ним пересоздаются все службы платы (ниже), и правило
        # «старше суток» раз в сутки перезапускало плату целиком, с rtabmap и nav2 (выкатка №74, 18.12.2026: 36 из
        # 36). Роутер пересоздаётся, когда сменились его образ, настройки compose или файлы под его томами. Так же
        # не трогаются службы из AGE_EXEMPT.
        age_exempt = service.startswith(ROUTER_PREFIX) or service in AGE_EXEMPT
        if max_age_seconds > 0 and age > max_age_seconds and not age_exempt:
            reasons.append(f"работает {age / 3600:.0f} ч (> {max_age_hours:g} ч)")
        if reasons and SERVICE_NAME.fullmatch(service):
            plan.force[service] = reasons

    # Службы без правила возраста суточного перезапуска не получают — сколько они работают, видно строкой плана
    # (`vector`, 19.12.2026: «живёт N суток» должно быть на виду в отчёте выкатки).
    if max_age_seconds > 0:
        exempt = [
            f"{service} {_age_words((now - last_start(container)).total_seconds())}"
            for service, container in sorted(state.containers.items())
            if container.running and (service.startswith(ROUTER_PREFIX) or service in AGE_EXEMPT)
        ]
        if exempt:
            plan.notes.append("без правила возраста работают: " + ", ".join(exempt))

    # Роутер zenoh платы пересоздаётся — пересоздать вместе с ним все службы платы: узлы, оставшиеся без
    # перезапуска, ждут переподключения сессии, при полном перезапуске это было незаметно (`vector`, 17.12.2026).
    for service, container in sorted(state.containers.items()):
        if not container.running or not service.startswith(ROUTER_PREFIX):
            continue
        desired = state.images.get(service, "")
        desired_id = state.image_ids.get(desired)
        router_changes = service in plan.force or not state.same_image(desired_id, container.image_id)
        if router_changes:
            note = f"роутер {service} пересоздаётся — вместе с ним все службы платы"
            plan.notes.append(note)
            for other, other_container in sorted(state.containers.items()):
                if other_container.running and SERVICE_NAME.fullmatch(other):
                    plan.force.setdefault(other, []).append(note)
            break
    return plan


def _plan_tags(plan: Plan, state: State, service: str) -> None:
    """Какие теги поправить сервису, который остаётся на прежнем теге.

    Прежний тег у близнеца возвращается на работающий образ, а не на образ набора: под чужим ID compose счёл бы
    образ сменившимся и пересоздал контейнер.
    """
    container = state.containers[service]
    desired = state.images[service]
    is_twin = state.image_ids.get(desired) != container.image_id
    if state.image_ids.get(container.config_image) is None:
        plan.restore.append((container.image_id if is_twin else desired, container.config_image))
    if is_twin and (container.image_id, desired) not in plan.retag:
        plan.retag.append((container.image_id, desired))


def _under_any(path: str, sources: list[str]) -> bool:
    return any(path == source or path.startswith(source.rstrip("/") + "/") for source in sources)


def _age_words(seconds: float) -> str:
    """Возраст для отчёта: до часа — минуты, до двух суток — часы, дальше — сутки."""
    if seconds < 3600:
        return f"{max(seconds, 0) / 60:.0f} мин"
    if seconds < 48 * 3600:
        return f"{seconds / 3600:.0f} ч"
    return f"{seconds / 86400:.0f} сут"


def _one_line(value: str) -> str:
    """Строка отчёта не выходит за свою строку-комментарий: её читает `eval` по соседству."""
    return " ".join(value.split())


def _short(image_id: str | None) -> str:
    """`sha256:9098bfd47120…` — для отчёта хватает 12 знаков."""
    if not image_id:
        return "нет"
    return image_id.removeprefix("sha256:")[:12]


def content_key(item: dict) -> str:
    """Отпечаток содержимого образа по ответу `docker image inspect`: слои, настройки запуска, ОС и архитектура.

    Время сборки (`Created`, история образа) в отпечаток не входит: в ответе `docker image inspect` истории нет вовсе,
    а `Created` не берётся.
    """
    config = {key: value for key, value in (item.get("Config") or {}).items() if key not in CONFIG_VOLATILE}
    payload = {
        "layers": (item.get("RootFS") or {}).get("Layers") or [],
        "config": config,
        "os": item.get("Os") or "",
        "architecture": item.get("Architecture") or "",
        "variant": item.get("Variant") or "",
    }
    return hashlib.sha256(json.dumps(payload, sort_keys=True, ensure_ascii=False).encode("utf-8")).hexdigest()


def image_contents(image_ids: list[str]) -> dict[str, str]:
    """ID образа → отпечаток содержимого, одним `docker image inspect`. Образ без слоёв или не прочитан — его нет.

    docker печатает найденные образы и при коде 1 (часть ID не найдена) — их и берём. Ответ не разобран — пусто:
    сверка тогда только по ID, и compose пересоздаст контейнер, как до этой правки.
    """
    wanted = sorted({image_id for image_id in image_ids if image_id})
    if not wanted:
        return {}
    result = subprocess.run(  # noqa: S603
        ["docker", "image", "inspect", *wanted],
        capture_output=True,
        text=True,
        encoding="utf-8",
    )
    try:
        items = json.loads(result.stdout or "[]")
    except json.JSONDecodeError:
        return {}
    contents = {}
    for item in items if isinstance(items, list) else []:
        image_id = str(item.get("Id") or "")
        if image_id and (item.get("RootFS") or {}).get("Layers"):
            contents[image_id] = content_key(item)
    return contents


def render_env(plan: Plan, project: str) -> str:
    lines = [f"# plan_recreate: проект {_one_line(project)}"]
    lines += [f"# {_one_line(note)}" for note in plan.notes]
    for service, reasons in sorted(plan.force.items()):
        lines.append(f"# пересоздать {service}: {_one_line('; '.join(reasons))}")
    if not plan.keep and not plan.force:
        lines.append("# своих решений нет: что пересоздать, решит compose")
    lines += [f"export {name}={value}" for name, value in sorted(plan.keep.items())]
    lines.append(f"export ROBBOX_FORCE_RECREATE='{' '.join(sorted(plan.force))}'")
    if SERVICE_NAME.fullmatch(project):
        lines.append(f"export ROBBOX_COMPOSE_PROJECT='{project}'")
    return "\n".join(lines) + "\n"


# ── чтение платы ──────────────────────────────────────────────────────────────────────────────


def _run(command: list[str], cwd: Path | None = None) -> str:
    result = subprocess.run(command, cwd=cwd, capture_output=True, text=True, encoding="utf-8")  # noqa: S603
    if result.returncode != 0:
        raise PlanError(f"{' '.join(command[:4])}…: код {result.returncode}: {result.stderr.strip()[-300:]}")
    return result.stdout


def _parse_time(value: str) -> datetime:
    """`2026-12-17T07:42:27.427604825Z` → datetime UTC (наносекунды отбрасываются)."""
    match = re.match(r"^(\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d)(\.\d+)?(Z|[+-]\d\d:\d\d)$", value)
    if not match:
        raise PlanError(f"время контейнера не разобрано: {value!r}")
    stamp = match.group(1) + (match.group(2) or "")[:7] + ("+00:00" if match.group(3) == "Z" else match.group(3))
    return datetime.fromisoformat(stamp).astimezone(timezone.utc)


def _parse_started(value: str) -> datetime | None:
    """`State.StartedAt`. У ни разу не запускавшегося контейнера docker пишет `0001-01-01T00:00:00Z` — None.

    Не разобрано — тоже None: план тогда меряет от создания, как до этой правки, и не падает из-за одного поля.
    """
    if not value or value.startswith("0001-"):
        return None
    try:
        return _parse_time(value)
    except (PlanError, ValueError, OverflowError):
        return None


def collect(project_dir: Path) -> State:
    resolved = json.loads(_run(["docker", "compose", "--profile", "*", "config", "--format", "json"], project_dir))
    raw = json.loads(
        _run(["docker", "compose", "--profile", "*", "config", "--format", "json", "--no-interpolate"], project_dir)
    )
    project = str(resolved.get("name") or project_dir.name)
    services = resolved.get("services") or {}
    images = {name: str(spec.get("image") or "") for name, spec in services.items()}
    raw_images = {name: str((spec or {}).get("image") or "") for name, spec in (raw.get("services") or {}).items()}
    bind_sources = {
        name: [
            str(volume.get("source"))
            for volume in (spec.get("volumes") or [])
            if isinstance(volume, dict) and volume.get("type") == "bind" and volume.get("source")
        ]
        for name, spec in services.items()
    }

    ids = _run(["docker", "ps", "-aq", "--no-trunc", "--filter", f"label=com.docker.compose.project={project}"]).split()
    containers: dict[str, Container] = {}
    if ids:
        for item in json.loads(_run(["docker", "inspect", *ids])):
            labels = (item.get("Config") or {}).get("Labels") or {}
            service = labels.get("com.docker.compose.service")
            if not service or labels.get("com.docker.compose.oneoff") == "True":
                continue
            containers[service] = Container(
                service=service,
                name=str(item.get("Name", "")).lstrip("/"),
                config_image=str((item.get("Config") or {}).get("Image", "")),
                image_id=str(item.get("Image", "")),
                created=_parse_time(str(item.get("Created", ""))),
                running=bool((item.get("State") or {}).get("Running")),
                started=_parse_started(str((item.get("State") or {}).get("StartedAt", ""))),
            )

    image_ids: dict[str, str | None] = {}
    for reference in sorted({*images.values(), *(c.config_image for c in containers.values())} - {""}):
        image_ids[reference] = _image_id(reference)
    contents = image_contents([*(i for i in image_ids.values() if i), *(c.image_id for c in containers.values())])

    tracked_mtimes: dict[str, datetime] = {}
    top = Path(_run(["git", "rev-parse", "--show-toplevel"], project_dir).strip())
    # Повод пересоздать — файлы из git под томом сервиса; том вне репозитория — не настройки из git. `/:/rootfs:ro`
    # у cadvisor видит весь диск: любая правка настроек соседей пересоздавала его (выкатка №48, 17.12.2026).
    bind_sources = {name: [source for source in sources if _is_inside(source, top)] for name, sources in bind_sources.items()}
    inside = sorted({source for sources in bind_sources.values() for source in sources})
    if inside:
        relative = [str(Path(source).relative_to(top)) for source in inside]
        listed = _run(["git", "-C", str(top), "ls-files", "-z", "--", *relative]).split("\0")
        ignored = read_ignore(project_dir)
        for name in filter(None, listed):
            path = top / name
            if _ignored(path, project_dir, ignored):
                continue
            try:
                tracked_mtimes[str(path)] = datetime.fromtimestamp(path.stat().st_mtime, timezone.utc)
            except OSError:
                continue
    return State(project, images, raw_images, bind_sources, containers, image_ids, tracked_mtimes, contents)


def read_ignore(project_dir: Path) -> list[str]:
    """Шаблоны из ``.recreate-ignore`` проекта (путь от каталога проекта, fnmatch: ``*`` совпадает и с ``/``).

    Зачем: у служб Main том ``./config:/config`` целиком, а в ``config/site_gateway/`` лежат настройки шлюза площадки —
    отдельного проекта compose. Их правка (#6172) пересоздала 10 служб Main вместе с rtabmap и лидаром (выкатка
    №56, 17.12.2026). Файла нет — пусто.
    """
    try:
        text = (project_dir / IGNORE_FILE).read_text(encoding="utf-8")
    except OSError:
        return []
    return [line.strip() for line in text.splitlines() if line.strip() and not line.strip().startswith("#")]


def _ignored(path: Path, project_dir: Path, patterns: list[str]) -> bool:
    try:
        relative = path.relative_to(project_dir).as_posix()
    except ValueError:
        return False
    return any(fnmatch.fnmatchcase(relative, pattern) for pattern in patterns)


def _image_id(reference: str) -> str | None:
    """ID образа на плате по строке образа; None — такого образа нет."""
    result = subprocess.run(  # noqa: S603
        ["docker", "image", "inspect", "--format", "{{.Id}}", reference],
        capture_output=True,
        text=True,
        encoding="utf-8",
    )
    return result.stdout.strip() if result.returncode == 0 and result.stdout.strip() else None


def _is_inside(source: str, top: Path) -> bool:
    try:
        Path(source).relative_to(top)
    except ValueError:
        return False
    return True


def references_to_pull(state: State) -> list[str]:
    """Строки образов, которые стоит скачать до сверки: образа нет на плате, сервис работает, у него пин тега.

    Только пин даёт плану решение «тег остаётся»; остальные образы (роутер с постоянным тегом, cadvisor из сети)
    скачивать незачем — их решает compose.
    """
    wanted = set()
    for service, container in state.containers.items():
        desired = state.images.get(service, "")
        if not container.running or not desired or pin_variable(state.raw_images.get(service, "")) is None:
            continue
        if state.image_ids.get(desired) is None:
            wanted.add(desired)
    return sorted(wanted)


def pull_missing(state: State, timeout_s: float = PULL_TIMEOUT_S) -> list[str]:
    """Скачать образы из `references_to_pull` и обновить их ID в `state`; что сделано — заметками плана."""
    notes = []
    for reference in references_to_pull(state):
        try:
            result = subprocess.run(  # noqa: S603
                ["docker", "pull", "--quiet", reference],
                capture_output=True,
                text=True,
                encoding="utf-8",
                timeout=timeout_s,
            )
        except subprocess.TimeoutExpired:
            notes.append(f"образ {reference} не скачан за {timeout_s:g} с — сверка без него")
            continue
        if result.returncode != 0:
            error = _one_line(result.stderr.strip()[-200:])
            notes.append(f"образ {reference} не скачан (код {result.returncode}: {error}) — сверка без него")
            continue
        state.image_ids[reference] = new_id = _image_id(reference)
        if new_id and new_id not in state.image_contents:
            state.image_contents.update(image_contents([new_id]))
        notes.append(f"скачан образ {reference}: его не было на плате (профиль вне preflight)")
    return notes


def restore_tags(plan: Plan) -> list[str]:
    """Вернуть снятые прежние теги и поставить теги набора на работающие образы; что сделано — строками отчёта."""
    done = []
    for image, old in plan.restore:
        _run(["docker", "tag", image, old])
        done.append(f"# тег {old} возвращён (тот же образ, что {image})")
    for running_id, desired in plan.retag:
        # Сервис остаётся на прежнем теге, и compose тег набора не читает: не вышло — план всё равно верен.
        try:
            _run(["docker", "tag", running_id, desired])
        except PlanError as error:
            done.append(f"# тег {desired} остался на близнеце: {_one_line(str(error))}")
            continue
        done.append(f"# тег {desired} переставлен на работающий образ {_short(running_id)}: содержимое то же")
    return done


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("mode", choices=["env"])
    parser.add_argument("--project-dir", default=".")
    parser.add_argument("--max-age-hours", type=float, default=DEFAULT_MAX_AGE_HOURS)
    parser.add_argument("--restore-tags", action="store_true")
    parser.add_argument("--pull-missing", action="store_true")
    args = parser.parse_args(argv)
    try:
        state = collect(Path(args.project_dir).resolve())
        pulled = pull_missing(state) if args.pull_missing else []
        plan = plan_for(state, dict(os.environ), datetime.now(timezone.utc), args.max_age_hours)
        plan.notes[:0] = pulled
        restored = restore_tags(plan) if args.restore_tags else []
    except (PlanError, OSError, ValueError, json.JSONDecodeError) as error:
        print(f"plan_recreate: план не составлен: {error}", file=sys.stderr)
        return 1
    sys.stdout.write(render_env(plan, state.project))
    for line in restored:
        print(line)
    return 0


if __name__ == "__main__":
    sys.exit(main())
