#!/usr/bin/env python3
"""site_console_follow.py — консоль площадки следует за чекаутом (#6302, ADR-0178).

Зачем. Консоль площадки (контейнер ``rob-box-quest-site`` на сборочной машине) собирается отдельно от плат робота
и выкаткой не обновляется: после выкатки её меняли руками — образ с коммита чекаута, замена, проверка. На Lyrical
отставшая консоль не просто старая: ключ темы несёт хеш типа, и тему или службу с изменённым сообщением она молча
не слышит. Шаг выкатки держит консоль и клон стека площадки на том же коммите, что платы, — когда это безопасно.

Запуск — шаг выкатки, раннер на сборочной машине (сеансы считает ``site_gateway_follow.sh sessions``):

    python3 scripts/deploy/site_console_follow.py follow --commit <sha> --headset-sessions <N|unknown>

Скрипт идёт из чекаута выкатываемого коммита. Стек площадки он берёт из каталога ``SITE_HOME`` (по умолчанию
``/home/ros2/rob_box_site``): клон ``repo/`` (в нём ``docker/site/compose.site.yaml`` и всё, что консоль берёт с
диска томом), ``site.env``, ``logs/``. Раннеру этот каталог нужен тем же путём, что на машине: пути томов compose
отдаёт docker машины.

Та же ли консоль. Не по тегу, а по отпечатку входов образа (#6543): ``SOURCE_HASH`` по группам ``source_hash``
записи ``quest`` в ``docker/build-manifest.yaml``, формула — ``scripts/ci/source_hash.sh``. Образ несёт его меткой
``rob-box.source-hash``. Отпечаток чекаута равен метке работающей консоли, дистрибутив и архитектура те же — консоль
та же по содержимому, образ под новый коммит не нужен. Нет метки, отпечаток не посчитан или другой — тем же образ
не считается (Боцман, 20.12.2026).

Клон стека следует за чекаутом, как ``~/rob_box_project`` на платах: файлы, которые консоль берёт томом, всегда того
же коммита, что образ. git в клоне — от владельца клона (раннер — root: ``setpriv`` на uid и gid каталога), чтобы
файлы остались его. Клон с правками руками шаг не двигает.

Что делает, по порядку; на любом «нет» — строка и выход без изменений:

1. Консоль работает, её тег в ``site.env`` вида ``dev-<коммит>-<платформа>``. Тег другого вида ставили руками —
   такой образ шаг не трогает.
2. Скрипт идёт из чекаута коммита (с ним сверяются файлы и считается отпечаток).
3. Образ: тот же по содержимому (отпечаток) или по тегу — остаётся. Иначе нужен образ коммита: есть локально или в
   реестре; его метка отпечатка, если есть, равна отпечатку чекаута, а метка коммита
   (``org.opencontainers.image.revision``) называет этот коммит. Образа коммита нет — годится образ из демона машины
   с тем же отпечатком входов (тег другого коммита: пины ветки испытания входы консоли не трогают), в ``site.env``
   встаёт его тег. Нет и такого — «консоль отстала»: шаг образ не собирает.
4. Файлы консоли: compose-файл и всё, что консоль берёт томом из клона, сверяются с чекаутом. Образ тот же и файлы
   те же — консоль не трогается, только клон встаёт на коммит.
5. Иначе замена. Сеансов шлема нет: ни по счёту раннера (соединения на 443 и 8443), ни по ``/healthz`` самой консоли
   (``sessions_active``). Есть или счёт раннера неизвестен — «консоль ждёт»: замена рвёт сеанс на 30–40 с. Клон
   чистый (``git status``) — иначе «нужен человек».
6. Журнал прежней консоли — в ``logs/`` (строка с PIN в файл не попадает). Клон — на коммит (``git fetch`` коммита,
   если его нет, ``git checkout --detach``). Затем ``docker compose up -d --no-deps`` одной службы консоли: роутер и
   ворота площадки не пересоздаются; образ тот же — с ``--force-recreate``, чтобы консоль взяла новые файлы.
7. Проверка: ``healthy``; ``/healthz`` отвечает ``ok``; если прежняя консоль слышала робота — слышит и новая.
   Нет — откат: клон на прежний коммит, прежний образ. Расхождение версий сообщений (``robot.type_mismatch``,
   #6448) откатом не лечится: предупреждение с именами тем, новый образ остаётся.
8. Тег в ``site.env`` (прежний файл — рядом, ``site.env.bak-<время>``).

Роутер, ворота и сторож площадки читают свои файлы из того же клона, но только на старте. Роутер и ворота несут линк
робота — шаг их не перезапускает: если их файлы в коммите другие — предупреждение «перезапустить руками». Сторож
площадки линк не несёт: его файлы другие — шаг пересоздаёт его сам. Стек наблюдения (``compose.site-logs.yaml``,
promtail и агент сторожа контейнеров) — если поднят, тоже встаёт за клоном (``up -d``; файлы другие — заново).

Итог выкатки скрипт не красит: сбой — строка ``::warning``, «консоль ждёт» — ``::notice``, код 0. Код 2 — неверные
аргументы. В выкатке его зовёт шаг «[katana] Site console follows the checkout (#6302)» сразу после шага шлюза.

Проба шага без боевой консоли — на пробном стеке (``docker/site/compose.trial.yaml``): имена берутся из окружения.

    SITE_HOME=<каталог пробы> SITE_COMPOSE_PROJECT=site-trial SITE_COMPOSE_FILE=compose.trial.yaml \
    SITE_CONSOLE_SERVICE=trial-quest SITE_CONSOLE_CONTAINER=site-trial-quest \
        python3 scripts/deploy/site_console_follow.py follow --commit <sha> --headset-sessions 0

Порядок пробы — docs/runbooks/quest-site-probe.md, раздел 9.1.

Тесты: scripts/deploy/tests/test_site_console_follow.py (docker и git подставные).
"""

from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import os
import re
import shutil
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Optional

CONTAINER = "rob-box-quest-site"
COMPOSE_PROJECT = "site"
COMPOSE_FILE = "compose.site.yaml"
SERVICE = "quest"
#: Тег образа, который ставит сборка: ``dev-<7 знаков коммита>-<платформа>``. Коммит — отдельное слово между
#: дефисами: тег с датой (``stable-20261220``) под правило не попадает.
TAG_PATTERN = re.compile(r"^(?P<prefix>(?:[a-z0-9_.]+-)*)(?P<sha>[0-9a-f]{7})(?P<suffix>-[a-z0-9]+)?$")
#: Порт узла консоли на петлевом адресе, если ``site.env`` его не задаёт (``QUEST_WS_PORT`` в compose-файле).
DEFAULT_WS_PORT = "8766"
#: Одометрия робота у консоли не старше этого — «консоль слышит робота», мс.
ROBOT_HEARD_MAX_AGE_MS = 5000
#: Метка образа с коммитом, из которого он собран (ставит сборка).
REVISION_LABEL = "org.opencontainers.image.revision"
#: Метки отпечатка входов образа (#6543): ставят последние строки docker/site/quest/Dockerfile.
FINGERPRINT_LABEL = "rob-box.source-hash"
DISTRO_LABEL = "rob-box.ros-distro"
FINGERPRINT_PATTERN = re.compile(r"^[0-9a-f]{64}$")
#: Запись образа консоли в манифесте сборки: по её группам source_hash считается отпечаток чекаута.
MANIFEST_PI = "sound"
MANIFEST_SERVICE = "quest"
#: Имя образа консоли в compose-файле: ``…:quest-<дистрибутив>-<тег>``.
IMAGE_DISTRO = re.compile(r":quest-(?P<distro>[a-z]+)-")
#: Переменные ``site.env`` с такими словами в имени — секреты: их значений в журнале шага быть не должно.
SECRET_NAME = re.compile(r"PIN|PASSWORD|TOKEN|SECRET|KEY", re.IGNORECASE)
WARNING_TITLE = "Консоль площадки (#6302)"
RUNBOOK = "docs/runbooks/quest-site-probe.md, раздел 3.5"
# Файлы проб в docker/site/scripts. Каталог целиком берут томом ворота и сторож площадки, но читают они только свои
# стартовые скрипты; пробы (runbook консоли, разделы 8.2, 8.3, 9.1) зовут эти файлы сами. Их разница перезапуска служб
# площадки не просит: в выкатке набора №4 (21.12.2026) шаг попросил «перезапустить руками» из-за link_trial_*.py.
# Что каждый файл каталога — либо стартовый скрипт службы площадки, либо здесь, сверяет тест.
PROBE_ONLY_FILES = frozenset(
    {
        "docker/site/scripts/link_trial_check.py",
        "docker/site/scripts/link_trial_robot.py",
        "docker/site/scripts/trial_robot_probe.py",
    }
)
#: Сторож площадки (#5847) линк робота не несёт: его пересоздание никого не рвёт. Свой скрипт он читает только на
#: старте — когда скрипт в коммите другой (или другой compose-файл), шаг пересоздаёт сторожа сам (#6904: без этого
#: правка сторожа ждала человека). Роутер и ворота несут линк — их по-прежнему называет предупреждение.
WATCHDOG_SERVICE = "zenoh-site-watchdog"
WATCHDOG_FILES = frozenset({"docker/site/scripts/site_gate_watchdog.py"})
#: Стек наблюдения площадки (#6894, #6901): promtail журналов в Loki и агент сторожа контейнеров. Живёт отдельным
#: проектом из того же клона; поднимают его руками один раз (runbook консоли, раздел 3.9), дальше он следует за
#: клоном: ``up -d`` из клона, а если его файлы в коммите другие — с ``--force-recreate`` (читаются на старте).
LOGS_PROJECT = "site-logs"
LOGS_COMPOSE_FILE = "compose.site-logs.yaml"
LOGS_FILES = ("docker/site/compose.site-logs.yaml", "docker/site/promtail", "docker/common/scripts/health")
LOGS_RUNBOOK = "docs/runbooks/quest-site-probe.md, раздел 3.9"
#: Копии ``site.env`` перед сменой тега (``site.env.bak-<время>``): в каждой — PIN консоли. Шаг держит столько
#: последних; копии с другими именами (сделанные руками) не трогает. 22.12.2026 их было 88 за десять дней.
BACKUPS_KEPT = 20
BACKUP_NAME = re.compile(r"^site\.env\.bak-\d{8}T\d{4}(?:\d{2})?Z$")

Run = Callable[..., "tuple[int, str]"]


def run_command(args: list[str], *, cwd: Optional[str] = None, env: Optional[dict[str, str]] = None,
                timeout: float = 300.0) -> tuple[int, str]:
    """Команда: (код, stdout). stderr — в stdout: причина отказа docker нужна в предупреждении."""
    try:
        done = subprocess.run(  # noqa: S603 — аргументы собирает сам скрипт
            args, cwd=cwd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=timeout, check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as error:
        return 127, f"{type(error).__name__}: {error}"
    return done.returncode, done.stdout.decode("utf-8", "replace")


@dataclass
class Settings:
    """Где лежит стек площадки и сколько ждать."""

    site_home: Path
    workspace: Path
    health_timeout_s: float = 180.0
    robot_timeout_s: float = 60.0
    poll_s: float = 5.0
    # Имена стека. Другие — только у пробного стека (см. шапку).
    container: str = CONTAINER
    project: str = COMPOSE_PROJECT
    compose_file: str = COMPOSE_FILE
    service: str = SERVICE

    @property
    def stack_dir(self) -> Path:
        return self.site_home / "repo" / "docker" / "site"

    @property
    def clone_root(self) -> Path:
        return self.site_home / "repo"

    @property
    def env_file(self) -> Path:
        return self.site_home / "site.env"

    @property
    def logs_dir(self) -> Path:
        return self.site_home / "logs"


@dataclass
class Report:
    """Что скрипт сказал: строки журнала шага и предупреждения выкатки."""

    lines: list[str] = field(default_factory=list)
    #: Значения, которым в журнале шага не место (PIN консоли): вывод docker может их нести.
    secrets: list[str] = field(default_factory=list)

    def _say(self, line: str) -> None:
        for secret in self.secrets:
            if len(secret) >= 4:  # короче — не секрет, а цифра, которая есть в любом имени образа
                line = line.replace(secret, "<скрыто>")
        self.lines.append(line)
        print(line, flush=True)

    def note(self, text: str) -> None:
        self._say(f"консоль площадки: {text}")

    def notice(self, text: str) -> None:
        """Не сбой, а отложенная замена («консоль ждёт»): видно в итоге выкатки, но не жёлтым."""
        self._say(f"::notice title={WARNING_TITLE}::{text}")

    def warn(self, text: str) -> None:
        self._say(f"::warning title={WARNING_TITLE}::{text}")


def read_env_file(path: Path) -> dict[str, str]:
    """``site.env``: строки ``ИМЯ=значение``. Кавычки вокруг значения снимаются, как их снял бы shell."""
    values: dict[str, str] = {}
    for raw in path.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        name, value = line.split("=", 1)
        name = name.replace("export ", "", 1).strip()
        value = value.strip()
        if len(value) >= 2 and value[0] == value[-1] and value[0] in "'\"":
            value = value[1:-1]
        values[name] = value
    return values


def tag_for_commit(current_tag: str, commit: str) -> Optional[str]:
    """Тег образа того же вида для другого коммита; ``None`` — нынешний тег не вида ``…<коммит>-<платформа>``."""
    match = TAG_PATTERN.match(current_tag)
    if match is None:
        return None
    return f"{match.group('prefix')}{commit[:7]}{match.group('suffix') or ''}"


def tree_digest(root: Path) -> dict[str, str]:
    """Файлы каталога (или один файл): относительное имя -> sha256. Нет пути — пусто."""
    if root.is_file():
        return {".": hashlib.sha256(root.read_bytes()).hexdigest()}
    found: dict[str, str] = {}
    if not root.is_dir():
        return found
    for path in sorted(root.rglob("*")):
        if path.is_file() and "__pycache__" not in path.parts:
            found[path.relative_to(root).as_posix()] = hashlib.sha256(path.read_bytes()).hexdigest()
    return found


def tree_difference(ours: Path, theirs: Path) -> list[str]:
    """Имена файлов, которые в двух каталогах разные, есть только в одном или не читаются."""
    left, right = tree_digest(ours), tree_digest(theirs)
    return sorted(name for name in set(left) | set(right) if left.get(name) != right.get(name))


def short_list(names: list[str], limit: int = 5) -> str:
    shown = ", ".join(names[:limit])
    return shown if len(names) <= limit else f"{shown} и ещё {len(names) - limit}"


def last_line(output: str) -> str:
    """Последняя непустая строка вывода — причина отказа для предупреждения."""
    lines = [line.strip() for line in output.splitlines() if line.strip()]
    return lines[-1] if lines else "без вывода"


def source_hash_spec(workspace: Path) -> str:
    """Спецификация отпечатка консоли по чекауту — та же, что gen_build_matrix отдаёт сборке (нужен PyYAML)."""
    path = workspace / "scripts" / "ci" / "gen_build_matrix.py"
    spec = importlib.util.spec_from_file_location("gen_build_matrix_for_site_console", path)
    if spec is None or spec.loader is None:
        raise ImportError(f"нет {path}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    manifest = module.load_manifest(workspace / "docker" / "build-manifest.yaml")
    services = module.services_for_pi(manifest, MANIFEST_PI)
    context = module.build_context(manifest, docker_tag="dev")
    value = module.matrix_entry(MANIFEST_SERVICE, services, context)["source_hash_spec"]
    if not value.strip():
        raise ValueError(f"у {MANIFEST_SERVICE} в манифесте нет групп source_hash")
    return value


def default_euid() -> int:
    geteuid = getattr(os, "geteuid", None)
    return geteuid() if geteuid else -1


@dataclass(frozen=True)
class ImageIdentity:
    """Что образ говорит о себе: отпечаток входов (пусто — метки нет), дистрибутив и архитектура."""

    fingerprint: str
    distro: str
    arch: str


class Neighbours:
    """Службы площадки рядом с консолью, которые шаг ведёт за клоном сам: сторож площадки и стек наблюдения.

    Отдельно от :class:`ConsoleFollow`: консоль — замена с проверкой и откатом, а эти службы линк не несут — их
    достаточно пересоздать из клона и назвать, что вышло.
    """

    def __init__(self, step: "ConsoleFollow") -> None:
        self._step = step
        self._logs_changed: list[str] = []

    def snapshot(self) -> None:
        """До перехода клона: какие файлы стека наблюдения в коммите другие (после перехода сравнить не с чем)."""
        settings = self._step.settings
        changed: list[str] = []
        for relative in LOGS_FILES:
            names = tree_difference(settings.workspace / relative, settings.clone_root / relative)
            changed.extend(f"{relative}/{item}".rstrip("/.") for item in names)
        self._logs_changed = sorted(set(changed))

    def follow(self, others: list[str], head: str, env: dict[str, str]) -> list[str]:
        """Клон уже на ``head``. Пересоздать сторожа, если его файлы другие; стек наблюдения — за клоном.

        Возвращает файлы, которые остаются на человеке: роутера и ворот (их служба несёт линк)."""
        compose_name = f"docker/site/{self._step.settings.compose_file}"
        watchdog = [path for path in others if path in WATCHDOG_FILES or path == compose_name]
        if any(path in WATCHDOG_FILES for path in others) or compose_name in others:
            self._recreate_watchdog(watchdog, head, env)
        self._follow_logs(head, env)
        return [path for path in others if path not in WATCHDOG_FILES]

    def _recreate_watchdog(self, files: list[str], head: str, env: dict[str, str]) -> None:
        step = self._step
        model = step.stack_model(env)
        if model is None or WATCHDOG_SERVICE not in model["services"]:
            return  # пробный стек: сторожа в нём нет
        code, out = step.compose(
            "up", "-d", "--no-deps", "--pull", "never", "--force-recreate", WATCHDOG_SERVICE, env=env, timeout=180.0,
        )
        if code != 0:
            step.report.warn(
                f"сторож площадки не пересоздался на файлах {head[:9]} ({last_line(out)}) — работает прежний; "
                f"перезапустить руками ({RUNBOOK})"
            )
            return
        step.report.note(f"сторож площадки пересоздан на файлах {head[:9]} ({short_list(files)})")

    def _follow_logs(self, head: str, env: dict[str, str]) -> None:
        step = self._step
        compose_path = step.settings.stack_dir / LOGS_COMPOSE_FILE
        if not compose_path.is_file():
            return  # коммит старше стека наблюдения
        code, out = step.docker(
            "ps", "-a", "--filter", f"label=com.docker.compose.project={LOGS_PROJECT}", "--format", "{{.Names}}",
            timeout=60.0,
        )
        if code != 0:
            step.report.warn(f"стек наблюдения площадки: docker ps не ответил ({last_line(out)}) — не трогаю")
            return
        if not out.strip():
            step.report.note(
                f"стек наблюдения площадки ({LOGS_PROJECT}) не поднят — его поднимают руками: {LOGS_RUNBOOK}"
            )
            return
        recreate = ["--force-recreate"] if self._logs_changed else []
        code, out = step.docker(
            "compose", "-p", LOGS_PROJECT, "-f", str(compose_path), "up", "-d", "--pull", "missing", *recreate,
            env=env, cwd=compose_path.parent, timeout=300.0,
        )
        if code != 0:
            step.report.warn(
                f"стек наблюдения площадки не встал на {head[:9]} ({last_line(out)}) — поднять руками ({LOGS_RUNBOOK})"
            )
            return
        if self._logs_changed:
            step.report.note(
                f"стек наблюдения площадки пересоздан на файлах {head[:9]} ({short_list(self._logs_changed)})"
            )


class ConsoleFollow:
    """Один проход шага. Все обращения к docker — через ``run``; тесты подставляют свой."""

    def __init__(self, settings: Settings, run: Run = run_command, report: Optional[Report] = None,
                 sleep: Callable[[float], None] = time.sleep, clock: Callable[[], float] = time.monotonic,
                 stamp: Callable[[], str] = lambda: time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()),
                 spec_reader: Callable[[Path], str] = source_hash_spec, euid: Callable[[], int] = default_euid,
                 owner: Optional[Callable[[], Optional[tuple[int, int]]]] = None) -> None:
        self.settings = settings
        self.run = run
        self.report = report or Report()
        self.sleep = sleep
        self.clock = clock
        self.stamp = stamp
        self.spec_reader = spec_reader
        self.euid = euid
        self._owner = owner
        self._ws_port = DEFAULT_WS_PORT
        self.neighbours = Neighbours(self)

    # --- docker ---------------------------------------------------------------------------------------------------

    def docker(self, *args: str, env: Optional[dict[str, str]] = None, cwd: Optional[Path] = None,
               timeout: float = 300.0) -> tuple[int, str]:
        return self.run(["docker", *args], cwd=str(cwd) if cwd else None, env=env, timeout=timeout)

    def inspect(self, template: str) -> Optional[str]:
        code, out = self.docker("inspect", "-f", template, self.settings.container, timeout=60.0)
        return out.strip() if code == 0 else None

    def compose_env(self, site_env: dict[str, str], tag: str) -> dict[str, str]:
        env = dict(os.environ)
        env.update(site_env)
        env["QUEST_TAG"] = tag
        env.setdefault("QUEST_PLATFORM", "linux/amd64")
        return env

    def compose(self, *args: str, env: dict[str, str], timeout: float = 300.0) -> tuple[int, str]:
        """``docker compose`` стека. Файл — полным путём: по нему и по имени проекта compose узнаёт работающие
        контейнеры своими; вызов из другого каталога завёл бы рядом второй проект."""
        settings = self.settings
        return self.docker(
            "compose", "-p", settings.project, "-f", str(settings.stack_dir / settings.compose_file), *args,
            env=env, cwd=settings.stack_dir, timeout=timeout,
        )

    def stack_model(self, env: dict[str, str], root: Optional[Path] = None) -> Optional[dict]:
        """Стек площадки, как его видит compose: образы и тома служб. ``root`` — корень, чей compose-файл читать
        (по умолчанию клон стека); пути томов compose отдаёт от каталога этого файла."""
        if root is None:
            code, out = self.compose("config", "--format", "json", env=env, timeout=120.0)
        else:
            settings = self.settings
            compose_path = root / "docker" / "site" / settings.compose_file
            code, out = self.docker(
                "compose", "-p", settings.project, "-f", str(compose_path), "config", "--format", "json",
                env=env, cwd=compose_path.parent, timeout=120.0,
            )
        if code != 0:
            return None
        try:
            model = json.loads(out[out.index("{"):])
        except ValueError:
            return None
        return model if isinstance(model.get("services"), dict) else None

    def health(self) -> Optional[dict]:
        """``/healthz`` консоли изнутри её контейнера; ``None`` — ответа нет или он не разобран."""
        port = self._ws_port
        code, out = self.docker(
            "exec", self.settings.container, "curl", "-s", "--max-time", "5", f"http://127.0.0.1:{port}/healthz",
            timeout=30.0,
        )
        if code != 0:
            return None
        try:
            body = json.loads(out)
        except ValueError:
            return None
        return body if isinstance(body, dict) else None

    @staticmethod
    def robot_heard(health: Optional[dict]) -> bool:
        age = ((health or {}).get("robot") or {}).get("age_ms")
        return isinstance(age, int) and not isinstance(age, bool) and 0 <= age <= ROBOT_HEARD_MAX_AGE_MS

    # --- шаги -----------------------------------------------------------------------------------------------------

    def follow(self, commit: str, sessions: str) -> None:
        settings, report = self.settings, self.report
        state = self.inspect("{{.State.Status}}|{{.Config.Image}}")
        if state is None:
            report.note(f"контейнера {settings.container} нет — не трогаю (консоль поднимают руками: {RUNBOOK})")
            return
        status, _, image_now = state.partition("|")
        if status != "running":
            report.note(f"{settings.container} в состоянии {status} — не трогаю")
            return
        if not settings.env_file.is_file() or not (settings.stack_dir / settings.compose_file).is_file():
            report.warn(
                f"стек площадки в {settings.site_home} не виден (site.env или {settings.compose_file}) — консоль не "
                "трогаю; "
                "раннеру каталог нужен тем же путём, что на машине"
            )
            return
        site_env = read_env_file(settings.env_file)
        tag_now = site_env.get("QUEST_TAG", "")
        tag_want = tag_for_commit(tag_now, commit)
        report.secrets.extend(value for name, value in site_env.items() if SECRET_NAME.search(name))
        if tag_want is None:
            report.note(
                f"тег консоли в site.env ({tag_now or 'пусто'}) не вида dev-<коммит>-<платформа>: образ ставили "
                "руками — не трогаю"
            )
            return
        self._ws_port = site_env.get("QUEST_WS_PORT", DEFAULT_WS_PORT)
        head = self.workspace_head(commit)
        if head is None:
            return

        # Что работает: тот ли образ, что compose клона даёт по тегу из site.env (иначе откатываться некуда).
        model_now = self.stack_model(self.compose_env(site_env, tag_now))
        expected_now = (((model_now or {}).get("services") or {}).get(settings.service) or {}).get("image")
        if expected_now != image_now:
            report.warn(
                f"нужен человек: в site.env тег {tag_now}, а работает {image_now} — консоль ставили не из site.env. "
                f"Куда откатываться, шаг не знает — не трогаю ({RUNBOOK})"
            )
            return
        # Что нужно: compose-файл чекаута — тома служб в нём названы путями чекаута.
        model = self.stack_model(self.compose_env(site_env, tag_want), root=settings.workspace)
        image_want = (((model or {}).get("services") or {}).get(settings.service) or {}).get("image")
        if not image_want:
            report.warn(
                f"compose-файл коммита {head[:9]} не назвал образ службы {settings.service} — консоль не трогаю"
            )
            return

        fingerprint, unknown_why = self.checkout_fingerprint()
        identity_now = self.image_identity(image_now)
        same_by_content = bool(fingerprint) and identity_now is not None and identity_now.fingerprint == fingerprint
        distro = IMAGE_DISTRO.search(image_want)
        if same_by_content and identity_now is not None:
            arch_want = (TAG_PATTERN.match(tag_want).group("suffix") or "").lstrip("-")  # type: ignore[union-attr]
            same_by_content = identity_now.distro == (distro.group("distro") if distro else "") and (
                not arch_want or identity_now.arch == arch_want
            )
        same_image = image_want == image_now or same_by_content
        mounts = self.console_mounts(model)
        clone_head, dirty, clone_problem = self.clone_status(mounts)
        if clone_problem:
            report.warn(f"нужен человек: {clone_problem} — консоль и клон стека не трогаю ({RUNBOOK})")
            return
        console_diff, others_diff = self.mounted_differences(model)
        self.neighbours.snapshot()
        fingerprint_text = (
            f"отпечаток входов {fingerprint[:12]}" if fingerprint else f"отпечаток чекаута не посчитан: {unknown_why}"
        )

        if same_image and not console_diff:
            moved = ""
            if clone_head != head:
                problem = self.move_clone(head)
                if problem is not None:
                    report.warn(
                        f"консоль та же, но клон стека не встал на {head[:9]} ({problem}): файлы роутера и ворот "
                        f"площадки — прежнего коммита {clone_head[:9]} ({RUNBOOK})"
                    )
                    return
                moved = f"; клон стека {clone_head[:9]} → {head[:9]}"
                self.follow_others(others_diff, head, self.compose_env(site_env, tag_now))
            why = fingerprint_text if image_want != image_now else "тег коммита"
            report.note(f"консоль та же по содержимому ({why}), файлы консоли те же: {image_now} — не трогаю{moved}")
            return

        if dirty:
            report.warn(
                f"нужен человек: в клоне стека правки руками в файлах консоли ({len(dirty)}: {short_list(dirty)}). "
                f"Клон и консоль не трогаю ({RUNBOOK})"
            )
            return
        if clone_head == head and console_diff:
            report.warn(
                f"нужен человек: клон стека на коммите {head[:9]}, а файлы консоли в нём другие ({len(console_diff)}: "
                f"{short_list(console_diff)}) — консоль не трогаю ({RUNBOOK})"
            )
            return
        if same_image:
            image_target, tag_target = image_now, tag_now
        else:
            running = identity_now.fingerprint[:12] if identity_now and identity_now.fingerprint else "метки нет"
            chosen = self.image_for_commit(
                image_want, tag_want, commit, head, fingerprint,
                lag=f"работает {image_now} (отпечаток: {running}), а в коммите другие входы ({fingerprint_text})",
            )
            if chosen is None:
                return
            image_target, tag_target = chosen
        health_now = self.health()
        inside = (health_now or {}).get("sessions_active")
        if isinstance(inside, int) and not isinstance(inside, bool) and inside > 0:
            report.notice(
                f"консоль ждёт: по её /healthz в ней сеансов: {inside}; {image_now} → {image_target}. Заменит "
                f"следующая выкатка или человек руками ({RUNBOOK})"
            )
            return
        if sessions != "0":
            known = sessions.isdigit()
            report.notice(
                f"консоль ждёт: {'в ней сеансов: ' + sessions + ' (шлем)' if known else 'число сеансов неизвестно'}; "
                f"{image_now} → {image_target}. Заменит следующая выкатка или человек руками ({RUNBOOK})"
            )
            return
        self.replace(
            site_env, tag_now, tag_target, image_now, image_target, self.robot_heard(health_now),
            clone_from=clone_head, clone_to=head, others=others_diff,
        )

    def image_for_commit(
        self, image_want: str, tag_want: str, commit: str, head: str, fingerprint: str, *, lag: str
    ) -> Optional[tuple[str, str]]:
        """Образ, на который встаёт консоль, и его тег для ``site.env``; ``None`` — не встаёт (причина в журнале шага).

        Образ коммита выкатки: есть локально или в реестре, собран из тех же входов и с этого коммита. Его нет —
        образ того же отпечатка из демона машины (:meth:`twin_image`): пины ветки испытания входы консоли не трогают.
        """
        report = self.report
        if not self.image_available(image_want):
            twin = self.twin_image(image_want, tag_want, fingerprint)
            if twin is not None:
                report.note(f"образа {image_want} нет — беру {twin[0]}: тот же отпечаток входов {fingerprint[:12]}")
                return twin
            report.warn(
                f"консоль отстала: {lag}, образа {image_want} нет ни локально, ни в реестре, и образа с тем же "
                "отпечатком в демоне нет. Шаг образ не собирает: python3 scripts/ci/build_site_image.py "
                "--tag dev-<коммит>"
            )
            return None
        identity_want = self.image_identity(image_want)
        if identity_want is not None and identity_want.fingerprint and fingerprint and (
            identity_want.fingerprint != fingerprint
        ):
            report.warn(
                f"нужен человек: образ {image_want} собран из других входов (отпечаток "
                f"{identity_want.fingerprint[:12]}), чем в коммите {head[:9]} ({fingerprint[:12]}) — консоль не "
                "трогаю"
            )
            return None
        revision = self.image_revision(image_want)
        if revision and not (revision.startswith(commit) or commit.startswith(revision)):
            report.warn(
                f"нужен человек: образ {image_want} по метке собран с коммита {revision[:9]}, а выкатывается "
                f"{commit[:9]} — консоль не трогаю"
            )
            return None
        return image_want, tag_want

    def twin_image(self, image_want: str, tag_want: str, fingerprint: str) -> Optional[tuple[str, str]]:
        """Образ консоли из демона машины с тем же отпечатком входов, что у чекаута: (образ, тег); ``None`` — нет.

        Тот же репозиторий и тот же вид имени (``quest-<дистрибутив>-dev-<коммит>-<платформа>``), метки отпечатка и
        дистрибутива и архитектура — как у нужного образа. Отпечаток покрывает все входы образа (#6543), поэтому образ
        другого коммита с ним тот же по содержимому: так образ, собранный с вершины ветки, годится ветке испытания,
        где сверху только пины (#6302). Из нескольких — первый в выдаче ``docker images`` (самый новый).
        """
        match = TAG_PATTERN.match(tag_want)
        repository, _, name_want = image_want.rpartition(":")
        distro = IMAGE_DISTRO.search(image_want)
        if not fingerprint or match is None or distro is None or not name_want.endswith(tag_want):
            return None
        head = name_want[: len(name_want) - len(tag_want)]
        suffix = match.group("suffix") or ""
        code, out = self.docker(
            "images", "--filter", f"label={FINGERPRINT_LABEL}={fingerprint}", "--format", "{{.Repository}}:{{.Tag}}",
            timeout=60.0,
        )
        if code != 0:
            return None
        for candidate in (line.strip() for line in out.splitlines()):
            found_repository, _, found_name = candidate.rpartition(":")
            tag = found_name[len(head):]
            found = TAG_PATTERN.match(tag) if found_name.startswith(head) else None
            if found_repository != repository or found is None or (found.group("suffix") or "") != suffix:
                continue
            identity = self.image_identity(candidate)
            if identity is not None and identity.fingerprint == fingerprint and identity.distro == distro.group(
                "distro"
            ) and (not suffix or identity.arch == suffix.lstrip("-")):
                return candidate, tag
        return None

    def image_available(self, image: str) -> bool:
        code, _ = self.docker("image", "inspect", "-f", "{{.Id}}", image, timeout=60.0)
        if code == 0:
            return True
        code, _ = self.docker("pull", "-q", image, timeout=600.0)
        return code == 0

    def image_revision(self, image: str) -> str:
        """Коммит, с которого собран образ, по его метке; пусто — метки нет (образы до неё сверяются по тегу)."""
        code, out = self.docker(
            "image", "inspect", "-f", '{{index .Config.Labels "' + REVISION_LABEL + '"}}', image, timeout=60.0,
        )
        revision = out.strip().lower() if code == 0 else ""
        return revision if re.fullmatch(r"[0-9a-f]{7,40}", revision) else ""

    def image_identity(self, image: str) -> Optional[ImageIdentity]:
        """Метки отпечатка и архитектура образа; ``None`` — образа нет."""
        code, out = self.docker(
            "image", "inspect", "-f", "{{json .Config.Labels}}|{{.Architecture}}", image, timeout=60.0,
        )
        if code != 0:
            return None
        labels_text, _, arch = out.strip().rpartition("|")
        try:
            labels = json.loads(labels_text or "null") or {}
        except ValueError:
            labels = {}
        if not isinstance(labels, dict):
            labels = {}
        fingerprint = str(labels.get(FINGERPRINT_LABEL) or "")
        return ImageIdentity(
            fingerprint=fingerprint if FINGERPRINT_PATTERN.match(fingerprint) else "",
            distro=str(labels.get(DISTRO_LABEL) or ""),
            arch=arch.strip(),
        )

    def checkout_fingerprint(self) -> tuple[str, str]:
        """Отпечаток входов консоли по чекауту: (отпечаток, "") или ("", почему не посчитан)."""
        workspace = self.settings.workspace
        try:
            spec = self.spec_reader(workspace)
        except Exception as error:  # noqa: BLE001 — любой отказ значит «отпечатка нет», а не падение шага
            return "", f"спецификация не прочитана ({type(error).__name__}: {error})"
        code, out = self.run(
            ["bash", str(workspace / "scripts" / "ci" / "source_hash.sh"), spec], cwd=str(workspace), timeout=120.0,
        )
        value = out.strip()
        if code != 0 or not FINGERPRINT_PATTERN.match(value):
            return "", f"source_hash.sh: код {code}, {last_line(out)}"
        return value, ""

    def workspace_head(self, commit: str) -> Optional[str]:
        """Полный коммит чекаута, из которого идёт скрипт; ``None`` — это не чекаут выкатываемого коммита."""
        settings, report = self.settings, self.report
        code, out = self.run(
            ["git", "-c", "safe.directory=*", "-C", str(settings.workspace), "rev-parse", "HEAD"], timeout=30.0,
        )
        head = out.strip().lower()
        if code != 0 or not re.fullmatch(r"[0-9a-f]{40}", head) or not head.startswith(commit):
            here = head[:9] if code == 0 else "git не ответил"
            report.warn(
                f"скрипт идёт не из чекаута коммита {commit[:9]} (здесь {here}): сверить файлы стека не с чем — "
                "консоль не трогаю"
            )
            return None
        return head

    def relative_mounts(self, service: dict) -> list[str]:
        """Тома службы из чекаута — путями от корня репозитория. Тома не из чекаута (сокет docker) не в счёт."""
        found: list[str] = []
        for mount in service.get("volumes") or []:
            if mount.get("type") != "bind":
                continue
            try:
                relative = Path(str(mount.get("source", ""))).relative_to(self.settings.workspace)
            except ValueError:
                continue
            found.append(relative.as_posix())
        return found

    def console_mounts(self, model: dict) -> list[str]:
        """Что консоль берёт из клона: compose-файл и её тома."""
        settings = self.settings
        service = (model.get("services") or {}).get(settings.service) or {}
        return [f"docker/site/{settings.compose_file}", *self.relative_mounts(service)]

    def mounted_differences(self, model: dict) -> tuple[list[str], list[str]]:
        """Файлы, которые в чекауте не те, что в клоне: (консоли, других служб площадки). Пути — от корня клона.

        Compose-файл — общий: его разница нужна консоли (её служба могла поменяться) и названа у других служб
        (их шаг не пересоздаёт).
        """
        settings = self.settings
        console: list[str] = []
        others: list[str] = []
        compose_name = f"docker/site/{settings.compose_file}"
        if tree_difference(settings.workspace / compose_name, settings.clone_root / compose_name):
            console.append(compose_name)
            others.append(compose_name)
        for name, service in sorted((model.get("services") or {}).items()):
            for relative in self.relative_mounts(service):
                changed = tree_difference(settings.workspace / relative, settings.clone_root / relative)
                names = [f"{relative}/{item}".rstrip("/.") for item in changed]
                if name == settings.service:
                    console.extend(names)
                else:
                    others.extend(path for path in names if path not in PROBE_ONLY_FILES)
        return sorted(set(console)), sorted(set(others))

    def follow_others(self, others: list[str], head: str, env: dict[str, str]) -> None:
        """Клон на ``head``: сторож и стек наблюдения — за клоном (:class:`Neighbours`), роутер и ворота — руками."""
        others = self.neighbours.follow(others, head, env)
        if others:
            self.report.warn(
                f"клон стека на коммите {head[:9]}, а в нём другие файлы роутера или ворот площадки "
                f"({len(others)}: {short_list(others)}). Они читают их только на старте и несут линк робота — шаг их "
                f"не перезапускает: перезапустить руками ({RUNBOOK})"
            )

    # --- клон стека -----------------------------------------------------------------------------------------------

    def clone_owner(self) -> Optional[tuple[int, int]]:
        if self._owner is not None:
            return self._owner()
        try:
            info = self.settings.clone_root.stat()
        except OSError:
            return None
        return info.st_uid, info.st_gid

    def git_clone(self, *args: str, timeout: float = 120.0) -> tuple[int, str]:
        """git в клоне стека от его владельца: файлы остаются его, ``safe.directory`` не нужен."""
        settings = self.settings
        owner = self.clone_owner()
        if owner is None:
            return 127, f"клон {settings.clone_root} не читается"
        command = ["git", "-C", str(settings.clone_root), *args]
        euid = self.euid()
        if euid != owner[0]:
            if euid != 0:
                return 126, f"раннер (uid {euid}) не владелец клона (uid {owner[0]}) и не root"
            command = ["setpriv", f"--reuid={owner[0]}", f"--regid={owner[1]}", "--clear-groups", "--", *command]
        env = dict(os.environ, HOME=str(settings.site_home), GIT_TERMINAL_PROMPT="0")
        return self.run(command, env=env, timeout=timeout)

    def clone_status(self, paths: list[str]) -> tuple[str, list[str], str]:
        """(HEAD клона, правки руками в этих путях, причина отказа). Причина не пуста — состояние клона неизвестно.

        Правка — изменённый, новый или игнорируемый git файл: всё, чего нет в коммите, консоль взяла бы с диска.
        """
        code, out = self.git_clone("rev-parse", "HEAD", timeout=30.0)
        head = out.strip().lower()
        if code != 0 or not re.fullmatch(r"[0-9a-f]{40}", head):
            return "", [], f"git rev-parse в клоне стека: {last_line(out)}"
        code, out = self.git_clone(
            "status", "--porcelain", "--untracked-files=all", "--ignored", "--", *paths, timeout=60.0,
        )
        if code != 0:
            return head, [], f"git status в клоне стека: {last_line(out)}"
        dirty = sorted(line[3:].strip() for line in out.splitlines() if len(line) > 3)
        return head, dirty, ""

    def move_clone(self, commit: str) -> Optional[str]:
        """Клон на коммит. ``None`` — встал; иначе причина: git отказал до смены файлов, клон там, где был."""
        code, _ = self.git_clone("cat-file", "-e", f"{commit}^{{commit}}", timeout=30.0)
        if code != 0:
            code, out = self.git_clone("fetch", "--quiet", "--no-recurse-submodules", "origin", commit, timeout=300.0)
            if code != 0:
                return f"git fetch {commit[:9]}: {last_line(out)}"
        code, out = self.git_clone("checkout", "--quiet", "--detach", commit, timeout=120.0)
        if code != 0:
            return f"git checkout {commit[:9]}: {last_line(out)}"
        return None

    # --- замена ---------------------------------------------------------------------------------------------------

    def replace(self, site_env: dict[str, str], tag_now: str, tag_want: str, image_now: str, image_want: str,
                heard_before: bool, *, clone_from: str, clone_to: str, others: list[str]) -> None:
        report = self.report
        saved = self.save_journal(tag_now, "")
        what = f"{image_now} → {image_want}" if image_want != image_now else f"{image_now} заново: файлы консоли другие"
        report.note(
            f"{what}; сеансов нет"
            + (f"; журнал прежней консоли — {saved}" if saved else "; журнал прежней консоли сохранить не удалось")
        )
        moved = clone_from != clone_to
        if moved:
            problem = self.move_clone(clone_to)
            if problem is not None:
                report.warn(
                    f"клон стека не встал на {clone_to[:9]} ({problem}) — консоль не трогаю, она прежняя ({RUNBOOK})"
                )
                return
        started = self.clock()
        problem = self.bring_up(site_env, tag_want, image_want, heard_before, recreate=image_want == image_now)
        if problem is None:
            waited = self.clock() - started
            if tag_want != tag_now:
                self.write_tag(tag_now, tag_want)
            mismatch = ((self.health() or {}).get("robot") or {}).get("type_mismatch")
            if isinstance(mismatch, list) and mismatch:
                report.warn(
                    f"консоль на {image_want} и робот собраны не с одного набора — версии сообщений расходятся "
                    f"({len(mismatch)}: {short_list([str(item) for item in mismatch])}). Эти темы и службы молча не "
                    "работают; откат не поможет — нужны образы плат и консоли с одного коммита"
                )
            if moved:
                self.follow_others(others, clone_to, self.compose_env(site_env, tag_want))
            report.note(
                f"заменена: {image_want}, healthy за {waited:.0f} с"
                + (f"; клон стека {clone_from[:9]} → {clone_to[:9]}" if moved else "")
                + ("; робота слышит" if heard_before else "; робота не слышала и прежняя")
                + ("; версии сообщений совпали" if mismatch == [] else "")
            )
            return
        failed_log = self.save_journal(tag_want, "_failed")
        clone_back = self.move_clone(clone_from) if moved else None
        back = self.bring_up(site_env, tag_now, image_now, False, recreate=True)
        if back is None and clone_back is None:
            report.warn(
                f"замена не удалась: {problem}. Откатил на {image_now}"
                + (f", клон стека — на {clone_from[:9]}" if moved else "")
                + ", консоль healthy"
                + (f"; журнал новой консоли — {failed_log}" if failed_log else "")
            )
            return
        report.warn(
            f"ЗАМЕНА НЕ УДАЛАСЬ И ОТКАТ НЕ ПРОШЁЛ: {problem}; откат на {image_now}: {back or 'встала'}"
            + (f"; клон стека на {clone_from[:9]}: {clone_back}" if clone_back else "")
            + f". Консоль площадки не работает или работает на чужих файлах — поднимать руками ({RUNBOOK})"
        )

    def bring_up(self, site_env: dict[str, str], tag: str, image: str, need_robot: bool,
                 recreate: bool = False) -> Optional[str]:
        """Поставить консоль на образ с этим тегом и дождаться её. ``None`` — встала; иначе — что не так.

        ``recreate`` — тот же образ: compose сам консоль не пересоздаст, а ей нужно взять новые файлы с диска.
        """
        settings = self.settings
        code, out = self.compose(
            "up", "-d", "--no-deps", "--pull", "never", *(["--force-recreate"] if recreate else []), settings.service,
            env=self.compose_env(site_env, tag), timeout=300.0,
        )
        if code != 0:
            return f"docker compose up не прошёл: {out.strip().splitlines()[-1] if out.strip() else 'без вывода'}"
        deadline = self.clock() + settings.health_timeout_s
        state = ""
        while True:
            state = self.inspect("{{if .State.Health}}{{.State.Health.Status}}{{end}}|{{.Config.Image}}") or ""
            if state == f"healthy|{image}" or self.clock() >= deadline:
                break
            self.sleep(settings.poll_s)
        if state != f"healthy|{image}":
            return f"консоль не healthy за {settings.health_timeout_s:.0f} с (сейчас: {state or 'нет данных'})"
        health = self.health()
        if (health or {}).get("status") != "ok":
            return f"/healthz новой консоли не «ok» ({'нет ответа' if health is None else health.get('status')})"
        if need_robot:
            deadline = self.clock() + settings.robot_timeout_s
            while not self.robot_heard(health) and self.clock() < deadline:
                self.sleep(settings.poll_s)
                health = self.health()
            if not self.robot_heard(health):
                return f"прежняя консоль робота слышала, новая за {settings.robot_timeout_s:.0f} с — нет"
        return None

    def save_journal(self, tag: str, suffix: str) -> Optional[str]:
        """Журнал контейнера консоли в ``logs/``; строка с PIN в файл не попадает."""
        settings = self.settings
        code, out = self.docker("logs", "--timestamps", settings.container, timeout=120.0)
        if code != 0:
            return None
        target = settings.logs_dir / f"{settings.container}_{tag}{suffix}_{self.stamp()}.log"
        try:
            settings.logs_dir.mkdir(parents=True, exist_ok=True)
            kept = [line for line in out.splitlines() if "PIN" not in line]
            target.write_text("\n".join(kept) + "\n", encoding="utf-8")
            self.keep_owner(target, settings.logs_dir)
        except OSError:
            return None
        return str(target)

    def write_tag(self, tag_now: str, tag_want: str) -> None:
        """Новый тег в ``site.env``: строка ``QUEST_TAG`` меняется на месте, прежний файл — рядом."""
        env_file = self.settings.env_file
        try:
            text = env_file.read_text(encoding="utf-8")
            replaced, count = re.subn(
                r"(?m)^(\s*(?:export\s+)?QUEST_TAG=).*$", lambda found: found.group(1) + tag_want, text,
            )
            if count != 1:
                raise OSError(f"строк QUEST_TAG в файле: {count}")
            backup = env_file.with_name(f"{env_file.name}.bak-{self.stamp()}")
            shutil.copy2(env_file, backup)
            self.keep_owner(backup, env_file)
            self.prune_backups(env_file, keep=backup)
            with open(env_file, "r+", encoding="utf-8", newline="") as handle:  # на месте: владелец и права прежние
                handle.seek(0)
                handle.write(replaced)
                handle.truncate()
        except OSError as error:
            self.report.warn(
                f"консоль заменена, но тег в {env_file} не записан ({error}): там всё ещё {tag_now}. Впишите "
                f"QUEST_TAG={tag_want} руками, иначе следующий запуск стека вернёт прежний образ"
            )

    @staticmethod
    def prune_backups(env_file: Path, keep: Path) -> None:
        """Оставить ``BACKUPS_KEPT`` последних копий вида ``site.env.bak-<время>``; не удалилась — не беда.

        Только что сделанная копия ``keep`` остаётся всегда: часы машины могли уйти назад, и по имени она не последняя.
        """
        if env_file.name != "site.env":
            return
        copies = sorted(
            path for path in env_file.parent.iterdir() if BACKUP_NAME.match(path.name) and path.name != keep.name
        )
        for old in copies[: max(0, len(copies) - (BACKUPS_KEPT - 1))]:
            try:
                old.unlink()
            except OSError:
                pass

    @staticmethod
    def keep_owner(path: Path, like: Path) -> None:
        """Владелец как у соседнего файла: раннер пишет от своего пользователя, а каталог — пользователя машины."""
        try:
            owner = like.stat()
            os.chown(path, owner.st_uid, owner.st_gid)
        except (AttributeError, OSError):
            pass


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(prog="site_console_follow", description="Консоль площадки следует за чекаутом")
    commands = parser.add_subparsers(dest="command", required=True)
    follow = commands.add_parser("follow", help="поставить консоль на образ выкатываемого коммита")
    follow.add_argument("--commit", required=True, help="выкатываемый коммит (полный или от 7 знаков)")
    follow.add_argument("--headset-sessions", required=True, help="число сеансов консоли или unknown")
    try:
        options = parser.parse_args(argv)
    except SystemExit as stop:
        return 0 if stop.code == 0 else 2
    commit = options.commit.strip().lower()
    sessions = options.headset_sessions.strip()
    if not re.fullmatch(r"[0-9a-f]{7,40}", commit):
        print(f"site_console_follow: --commit ждёт коммит от 7 знаков, получено: {options.commit}", file=sys.stderr)
        return 2
    if sessions != "unknown" and not sessions.isdigit():
        print(f"site_console_follow: --headset-sessions ждёт число или unknown, получено: {sessions}", file=sys.stderr)
        return 2
    settings = Settings(
        site_home=Path(os.environ.get("SITE_HOME", "/home/ros2/rob_box_site")),
        workspace=Path(__file__).resolve().parents[2],
        health_timeout_s=float(os.environ.get("SITE_CONSOLE_HEALTH_TIMEOUT_S", "180")),
        robot_timeout_s=float(os.environ.get("SITE_CONSOLE_ROBOT_TIMEOUT_S", "60")),
        poll_s=float(os.environ.get("SITE_CONSOLE_POLL_S", "5")),
        container=os.environ.get("SITE_CONSOLE_CONTAINER", CONTAINER),
        project=os.environ.get("SITE_COMPOSE_PROJECT", COMPOSE_PROJECT),
        compose_file=os.environ.get("SITE_COMPOSE_FILE", COMPOSE_FILE),
        service=os.environ.get("SITE_CONSOLE_SERVICE", SERVICE),
    )
    report = Report()
    try:
        ConsoleFollow(settings, report=report).follow(commit, sessions)
    except Exception as error:  # noqa: BLE001 — итог выкатки шаг не красит
        report.warn(
            f"шаг упал ({type(error).__name__}: {error}) — проверьте консоль руками: "
            f"docker ps --filter name={settings.container}"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
