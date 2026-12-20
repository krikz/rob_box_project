#!/usr/bin/env python3
"""site_console_follow.py — консоль площадки следует за чекаутом (#6302, ADR-0178).

Зачем. Консоль площадки (контейнер ``rob-box-quest-site`` на сборочной машине) собирается отдельно от плат робота
и выкаткой не обновляется: после выкатки её меняли руками — образ с коммита чекаута, замена, проверка. На Lyrical
отставшая консоль не просто старая: ключ темы несёт хеш типа, и тему или службу с изменённым сообщением она молча
не слышит. Шаг выкатки ставит консоль на образ того же коммита, что платы, — когда это безопасно.

Запуск — шаг выкатки, раннер на сборочной машине (сеансы считает ``site_gateway_follow.sh sessions``):

    python3 scripts/deploy/site_console_follow.py follow --commit <sha> --headset-sessions <N|unknown>

Скрипт идёт из чекаута выкатываемого коммита. Стек площадки он берёт из каталога ``SITE_HOME`` (по умолчанию
``/home/ros2/rob_box_site``): ``repo/docker/site/compose.site.yaml``, ``site.env``, ``logs/``. Раннеру этот каталог
нужен тем же путём, что на машине: пути томов compose отдаёт docker машины.

Что делает, по порядку; на любом «нет» — строка и выход без изменений:

1. Консоль работает, её тег в ``site.env`` вида ``dev-<коммит>-<платформа>``. Тег другого вида ставили руками —
   такой образ шаг не трогает.
2. Образ консоли с нужного коммита — не тот, что работает. Тот же — делать нечего.
3. Образ есть: локально или в реестре. Сам шаг образ не собирает — его делает сборка. Нет образа — «консоль отстала».
   У образа с меткой коммита (``org.opencontainers.image.revision``) метка обязана назвать этот коммит.
4. Файлы стека в ``SITE_HOME`` те же, что в коммите: сам compose-файл и всё, что консоль берёт с диска томом.
   Разные — «нужен человек»: новый образ на прежних файлах — несогласованный набор (runbook, раздел 3.5).
   Файлы других служб площадки (роутер, ворота, сторож) шаг не трогает и о разнице только предупреждает.
5. Сеансов шлема нет: ни по счёту раннера (соединения на 443 и 8443), ни по ``/healthz`` самой консоли
   (``sessions_active``). Есть или счёт раннера неизвестен — «консоль ждёт»: замена рвёт сеанс на 30–40 с.
6. Журнал прежней консоли — в ``logs/`` (строка с PIN в файл не попадает). Затем ``docker compose up -d --no-deps``
   одной службы консоли с новым тегом: роутер и ворота площадки не пересоздаются.
7. Проверка: ``healthy``; ``/healthz`` отвечает ``ok``; если прежняя консоль слышала робота — слышит и новая.
   Нет — откат на прежний образ. Расхождение версий сообщений (``robot.type_mismatch``, #6448) откатом не лечится:
   предупреждение с именами тем, новый образ остаётся.
8. Тег в ``site.env`` (прежний файл — рядом, ``site.env.bak-<время>``).

Итог выкатки скрипт не красит: сбой — строка ``::warning``, код 0. Код 2 — неверные аргументы.

Проба шага без боевой консоли — на пробном стеке (``docker/site/compose.trial.yaml``): имена берутся из окружения.

    SITE_HOME=<каталог пробы> SITE_COMPOSE_PROJECT=site-trial SITE_COMPOSE_FILE=compose.trial.yaml \
    SITE_CONSOLE_SERVICE=trial-quest SITE_CONSOLE_CONTAINER=site-trial-quest \
        python3 scripts/deploy/site_console_follow.py follow --commit <sha> --headset-sessions 0

Порядок пробы — docs/runbooks/quest-site-probe.md, раздел 9.1.

Тесты: scripts/deploy/tests/test_site_console_follow.py (docker подставной).
"""

from __future__ import annotations

import argparse
import hashlib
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
#: Переменные ``site.env`` с такими словами в имени — секреты: их значений в журнале шага быть не должно.
SECRET_NAME = re.compile(r"PIN|PASSWORD|TOKEN|SECRET|KEY", re.IGNORECASE)
WARNING_TITLE = "Консоль площадки (#6302)"
RUNBOOK = "docs/runbooks/quest-site-probe.md, раздел 3.5"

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


class ConsoleFollow:
    """Один проход шага. Все обращения к docker — через ``run``; тесты подставляют свой."""

    def __init__(self, settings: Settings, run: Run = run_command, report: Optional[Report] = None,
                 sleep: Callable[[float], None] = time.sleep, clock: Callable[[], float] = time.monotonic,
                 stamp: Callable[[], str] = lambda: time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())) -> None:
        self.settings = settings
        self.run = run
        self.report = report or Report()
        self.sleep = sleep
        self.clock = clock
        self.stamp = stamp
        self._ws_port = DEFAULT_WS_PORT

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

    def stack_model(self, env: dict[str, str]) -> Optional[dict]:
        """Стек площадки, как его видит compose: образы и тома служб."""
        code, out = self.compose("config", "--format", "json", env=env, timeout=120.0)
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

        model = self.stack_model(self.compose_env(site_env, tag_want))
        service = ((model or {}).get("services") or {}).get(settings.service) or {}
        image_want = service.get("image")
        if not image_want:
            report.warn(
                f"compose не назвал образ службы {settings.service} в {settings.stack_dir / settings.compose_file} — "
                "консоль не трогаю"
            )
            return
        if image_want == image_now:
            report.note(f"образ тот же ({image_now}) — не трогаю")
            return
        if image_want.replace(tag_want, tag_now) != image_now:
            report.warn(
                f"нужен человек: в site.env тег {tag_now}, а работает {image_now} — консоль ставили не из site.env. "
                f"Куда откатываться, шаг не знает — не трогаю ({RUNBOOK})"
            )
            return
        if not self.image_available(image_want):
            report.warn(
                f"консоль отстала: работает {image_now}, а образа {image_want} нет ни локально, ни в реестре. "
                "Шаг образ не собирает: python3 scripts/ci/build_site_image.py --tag dev-<коммит>"
            )
            return
        revision = self.image_revision(image_want)
        if revision and not (revision.startswith(commit) or commit.startswith(revision)):
            report.warn(
                f"нужен человек: образ {image_want} по метке собран с коммита {revision[:9]}, а выкатывается "
                f"{commit[:9]} — консоль не трогаю"
            )
            return
        if not self.stack_files_agree(model, commit):
            return
        health_now = self.health()
        inside = (health_now or {}).get("sessions_active")
        if isinstance(inside, int) and not isinstance(inside, bool) and inside > 0:
            report.warn(
                f"консоль ждёт: по её /healthz в ней сеансов: {inside}; {image_now} → {image_want}. Заменит следующая "
                f"выкатка или человек руками ({RUNBOOK})"
            )
            return
        if sessions != "0":
            known = sessions.isdigit()
            report.warn(
                f"консоль ждёт: {'в ней сеансов: ' + sessions + ' (шлем)' if known else 'число сеансов неизвестно'}; "
                f"{image_now} → {image_want}. Заменит следующая выкатка или человек руками ({RUNBOOK})"
            )
            return
        self.replace(site_env, tag_now, tag_want, image_now, image_want, self.robot_heard(health_now))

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

    def stack_files_agree(self, model: dict, commit: str) -> bool:
        """Файлы стека в ``SITE_HOME`` те же, что в выкатываемом коммите. Скрипт идёт из чекаута этого коммита."""
        settings, report = self.settings, self.report
        code, head = self.run(
            ["git", "-c", "safe.directory=*", "-C", str(settings.workspace), "rev-parse", "HEAD"], timeout=30.0,
        )
        head = head.strip()
        if code != 0 or not head.startswith(commit[:7]):
            here = head[:9] if code == 0 else "git не ответил"
            report.warn(
                f"скрипт идёт не из чекаута коммита {commit[:9]} (здесь {here}): сверить файлы стека не с чем — "
                "консоль не трогаю"
            )
            return False
        ours = settings.workspace / "docker" / "site" / settings.compose_file
        if tree_difference(ours, settings.stack_dir / settings.compose_file):
            report.warn(
                f"нужен человек: {settings.compose_file} в коммите {commit[:9]} не тот, что в {settings.stack_dir}. "
                f"Стек площадки меняют с разбором ({RUNBOOK}) — консоль не трогаю"
            )
            return False
        console_diff: list[str] = []
        others_diff: list[str] = []
        for name, service in sorted(model["services"].items()):
            for mount in service.get("volumes") or []:
                source = Path(str(mount.get("source", "")))
                if mount.get("type") != "bind":
                    continue
                try:
                    relative = source.relative_to(settings.clone_root)
                except ValueError:
                    continue  # том не из клона стека: в коммите его нет, сверять не с чем
                changed = tree_difference(settings.workspace / relative, source)
                names = [f"{relative.as_posix()}/{item}".rstrip("/.") for item in changed]
                (console_diff if name == settings.service else others_diff).extend(names)
        if console_diff:
            names = sorted(set(console_diff))
            report.warn(
                f"нужен человек: файлы, которые консоль берёт с диска, в коммите {commit[:9]} другие ({len(names)}: "
                f"{short_list(names)}). Новый образ на прежних файлах — несогласованный набор; замена — {RUNBOOK}"
            )
            return False
        if others_diff:
            names = sorted(set(others_diff))
            report.warn(
                f"в коммите {commit[:9]} другие файлы роутера, ворот или сторожа площадки ({len(names)}: "
                f"{short_list(names)}). Шаг их не трогает — применить руками ({RUNBOOK}); консоль меняю"
            )
        return True

    def replace(self, site_env: dict[str, str], tag_now: str, tag_want: str, image_now: str, image_want: str,
                heard_before: bool) -> None:
        report = self.report
        saved = self.save_journal(tag_now, "")
        report.note(
            f"{image_now} → {image_want}; сеансов нет, файлы стека те же"
            + (f"; журнал прежней консоли — {saved}" if saved else "; журнал прежней консоли сохранить не удалось")
        )
        started = self.clock()
        problem = self.bring_up(site_env, tag_want, image_want, heard_before)
        if problem is None:
            waited = self.clock() - started
            self.write_tag(tag_now, tag_want)
            mismatch = ((self.health() or {}).get("robot") or {}).get("type_mismatch")
            if isinstance(mismatch, list) and mismatch:
                report.warn(
                    f"консоль на {image_want} и робот собраны не с одного набора — версии сообщений расходятся "
                    f"({len(mismatch)}: {short_list([str(item) for item in mismatch])}). Эти темы и службы молча не "
                    "работают; откат не поможет — нужны образы плат и консоли с одного коммита"
                )
            report.note(
                f"заменена: {image_want}, healthy за {waited:.0f} с"
                + ("; робота слышит" if heard_before else "; робота не слышала и прежняя")
                + ("; версии сообщений совпали" if mismatch == [] else "")
            )
            return
        failed_log = self.save_journal(tag_want, "_failed")
        back = self.bring_up(site_env, tag_now, image_now, False)
        if back is None:
            report.warn(
                f"замена не удалась: {problem}. Откатил на {image_now}, консоль healthy"
                + (f"; журнал новой консоли — {failed_log}" if failed_log else "")
            )
        else:
            report.warn(
                f"ЗАМЕНА НЕ УДАЛАСЬ И ОТКАТ НЕ ПРОШЁЛ: {problem}; откат на {image_now}: {back}. Консоль площадки не "
                f"работает — поднимать руками ({RUNBOOK})"
            )

    def bring_up(self, site_env: dict[str, str], tag: str, image: str, need_robot: bool) -> Optional[str]:
        """Поставить консоль на образ с этим тегом и дождаться её. ``None`` — встала; иначе — что не так."""
        settings = self.settings
        code, out = self.compose(
            "up", "-d", "--no-deps", "--pull", "never", settings.service,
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
