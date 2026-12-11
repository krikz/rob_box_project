#!/usr/bin/env python3
"""Образ собран из тех же исходников, что лежат в выкатываемом чекауте (issue #5286).

У сервиса часть поведения приходит из образа, часть — из чекаута на плате (тома
compose). Для nav2: параметры и дерево поведения монтируются из чекаута, а узлы
дерева зашиты в образ (docker/main/nav2/would_spin_on_stall.cpp). Дерево с узлом,
которого в образе нет, bt_navigator не загрузит. До этого шага деплой проверял
только, что закреплённый тег есть в реестре (#5110).

Что сверяется. Сервис с полем `sources` в docker/build-manifest.yaml закреплён в
docker/<pi>/.image-versions.<тег> как `<префикс>-<коммит>`; коммит — тот, с которого
шла сборка (`${GITHUB_SHA::7}` в "L: Build Pi Services" и "L: Build Single Service").
Для каждого пути из `sources` идентификатор объекта git (дерево каталога или blob
файла) в этом коммите обязан совпасть с идентификатором в HEAD чекаута. Совпал —
содержимое одинаково байт в байт, какой бы ни была история между коммитами
(squash, откат, правки рядом). Не совпал — образ собран из других исходников, и
деплой останавливается до первого ssh на плату.

Откуда берётся дерево коммита образа. Чекаут деплоя мелкий (fetch-depth: 1), коммита
образа в нём обычно нет. Тогда идентификатор спрашивается у GitHub:
`GET /repos/<repo>/commits/<коммит>` даёт полный хэш, а
`GET /repos/<repo>/contents/<родитель>?ref=<хэш>` — список, где у каталога стоит хэш
его дерева, а у файла — хэш blob (совпадение с `git rev-parse <коммит>:<путь>`
проверено 10.12.2026 на docker/main/nav2 в коммите 0f023c4). Если коммит есть
локально, сеть не нужна.

Сверить не удалось (пин без коммита, GitHub не ответил, коммит не найден) — это
отказ с причиной, а не «свежий».

    check_image_sources.py --image-tag dev

Окружение: GITHUB_REPOSITORY (krikz/rob_box_project), GITHUB_API_URL
(https://api.github.com), GITHUB_TOKEN или GH_TOKEN (необязателен; без него GitHub
даёт 60 запросов в час на адрес).

Коды возврата: 0 — образы с `sources` собраны из исходников чекаута; 1 — есть
расхождение или сверить не удалось (деплой останавливается, на платах ничего не
тронуто); 2 — неверный вызов, манифест или чекаут.
"""

from __future__ import annotations

import argparse
import http.client
import json
import os
import posixpath
import re
import subprocess
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path
from typing import Any, Callable, NamedTuple, Optional, Sequence

REPO_ROOT = Path(__file__).resolve().parents[2]
TITLE = "Deploy preflight (#5286)"

sys.path.insert(0, str(Path(__file__).resolve().parent))
try:
    import gen_build_matrix  # noqa: E402
except ImportError as import_problem:  # нет PyYAML — читать манифест нечем
    print(
        f"::error title={TITLE}::сверка не проведена — не загрузился читатель манифеста "
        f"scripts/ci/gen_build_matrix.py ({import_problem}); нужен PyYAML. Деплой остановлен до ssh"
    )
    sys.exit(2)
DEFAULT_REPOSITORY = "krikz/rob_box_project"
DEFAULT_API_URL = "https://api.github.com"

# `<префикс>-<коммит>`: dev-0f023c4, latest-b2e7144. Голый dev/latest коммита не несёт.
PIN_RE = re.compile(r"^[A-Za-z][A-Za-z0-9_.]*-(?P<commit>[0-9a-f]{7,40})$")

# Паузы между попытками запроса к GitHub: сеть сборочной машины рвётся на секунды.
RETRY_DELAYS: tuple[float, ...] = (2.0, 5.0)
REQUEST_TIMEOUT_SECONDS = 20.0

# Сколько записей каталога отдаёт contents API; длиннее — список обрезан.
CONTENTS_LIMIT = 1000
NAMES_SHOWN = 8


class Unverifiable(Exception):
    """Сверить не удалось; текст — причина для человека."""


class Misconfigured(Exception):
    """Манифест или чекаут не дают провести сверку вовсе (exit 2)."""


# --- чекаут ---------------------------------------------------------------


class Checkout:
    """Чтение объектов git из локального чекаута. Ничего не меняет и не качает."""

    def __init__(self, root: Path) -> None:
        self.root = root

    def _git(self, *args: str) -> subprocess.CompletedProcess:
        return subprocess.run(
            ["git", "-C", str(self.root), *args],
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
        )

    def head(self) -> str:
        proc = self._git("rev-parse", "--verify", "--quiet", "HEAD^{commit}")
        if proc.returncode != 0 or not proc.stdout.strip():
            raise Misconfigured(f"{self.root}: не чекаут git или в нём нет HEAD")
        return proc.stdout.strip()

    def has_commit(self, commit: str) -> bool:
        proc = self._git("rev-parse", "--verify", "--quiet", f"{commit}^{{commit}}")
        return proc.returncode == 0 and bool(proc.stdout.strip())

    def full_commit(self, commit: str) -> str:
        return self._git(
            "rev-parse", "--verify", "--quiet", f"{commit}^{{commit}}"
        ).stdout.strip()

    def commit_date(self, commit: str) -> str:
        return self._git("show", "-s", "--format=%cs", commit).stdout.strip()

    def object_id(self, rev: str, path: str) -> Optional[str]:
        """Идентификатор дерева или blob по пути; None — пути в этом коммите нет."""
        proc = self._git("rev-parse", "--verify", "--quiet", f"{rev}:{path}")
        if proc.returncode != 0 or not proc.stdout.strip():
            return None
        return proc.stdout.strip()

    def listing(self, rev: str, path: str) -> dict[str, str]:
        """{имя: идентификатор} для записей каталога; пусто, если это не каталог."""
        proc = self._git("ls-tree", "-z", rev, f"{path}/")
        if proc.returncode != 0:
            return {}
        entries: dict[str, str] = {}
        for record in proc.stdout.split("\0"):
            if "\t" not in record:
                continue
            meta, entry_path = record.split("\t", 1)
            entries[posixpath.basename(entry_path)] = meta.split()[2]
        return entries


# --- GitHub ---------------------------------------------------------------


class GitHub:
    """Чтение объектов git через REST GitHub (только GET)."""

    def __init__(
        self,
        api_url: str,
        repository: str,
        token: str = "",
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        self.api_url = api_url.rstrip("/")
        self.repository = repository
        self.token = token
        self.sleep = sleep

    def _get(
        self, route: str, query: Optional[dict[str, str]] = None
    ) -> tuple[int, Any]:
        """(код HTTP, разобранный JSON). Сеть и 5xx — с повтором, затем Unverifiable."""
        url = f"{self.api_url}/repos/{self.repository}/{route}"
        if query:
            url += "?" + urllib.parse.urlencode(query)
        headers = {
            "Accept": "application/vnd.github+json",
            "X-GitHub-Api-Version": "2022-11-28",
            "User-Agent": "rob-box-deploy-preflight",
        }
        if self.token:
            headers["Authorization"] = f"Bearer {self.token}"
        last_problem = ""
        for attempt in range(len(RETRY_DELAYS) + 1):
            if attempt:
                self.sleep(RETRY_DELAYS[attempt - 1])
            request = urllib.request.Request(url, headers=headers)
            try:
                with urllib.request.urlopen(
                    request, timeout=REQUEST_TIMEOUT_SECONDS
                ) as response:
                    return response.status, json.loads(response.read().decode("utf-8"))
            except urllib.error.HTTPError as error:
                body = error.read().decode("utf-8", errors="replace")
                if error.code >= 500:
                    last_problem = f"HTTP {error.code}"
                    continue
                try:
                    payload = json.loads(body)
                except ValueError:
                    payload = {"message": body[:200]}
                return error.code, payload
            except (OSError, ValueError, http.client.HTTPException) as error:
                last_problem = (
                    str(getattr(error, "reason", error)) or type(error).__name__
                )
        raise Unverifiable(
            f"GitHub ({self.api_url}) не ответил за {len(RETRY_DELAYS) + 1} попытки: {last_problem}"
        )

    @staticmethod
    def _message(payload: Any) -> str:
        if isinstance(payload, dict) and payload.get("message"):
            return f": {payload['message']}"
        return ""

    def commit(self, commit: str) -> tuple[str, str]:
        """(полный хэш, дата коммита ГГГГ-ММ-ДД) по короткому хэшу из пина."""
        status, payload = self._get(f"commits/{commit}")
        if status == 200 and isinstance(payload, dict) and payload.get("sha"):
            date = str(
                ((payload.get("commit") or {}).get("committer") or {}).get("date") or ""
            )
            return str(payload["sha"]), date[:10]
        if status in (404, 422):
            raise Unverifiable(
                f"коммита {commit} в {self.repository} нет (HTTP {status}{self._message(payload)}) — "
                f"образ собран с ветки, которой больше нет, или пин записан неверно"
            )
        raise Unverifiable(
            f"GitHub ответил HTTP {status} на запрос коммита {commit}{self._message(payload)}"
        )

    def _contents(self, full_commit: str, path: str) -> Optional[list[dict[str, Any]]]:
        """Записи каталога в коммите; None — каталога нет (или это файл)."""
        route = "contents/" + urllib.parse.quote(path) if path else "contents"
        status, payload = self._get(route, {"ref": full_commit})
        if status == 404:
            return None
        if status != 200:
            raise Unverifiable(
                f"GitHub ответил HTTP {status} на список {path or '/'} в коммите {full_commit[:7]}"
                f"{self._message(payload)}"
            )
        if not isinstance(payload, list):
            return None
        return payload

    def object_id(self, full_commit: str, path: str) -> Optional[str]:
        """Идентификатор дерева или blob по пути; None — пути в этом коммите нет."""
        parent, name = posixpath.split(path)
        entries = self._contents(full_commit, parent)
        if entries is None:
            return None
        for entry in entries:
            if entry.get("name") == name:
                return str(entry.get("sha") or "") or None
        if len(entries) >= CONTENTS_LIMIT:
            raise Unverifiable(
                f"в каталоге {parent or '/'} не меньше {CONTENTS_LIMIT} записей — GitHub отдаёт список "
                f"обрезанным, {name} в нём не найти"
            )
        return None

    def listing(self, full_commit: str, path: str) -> dict[str, str]:
        entries = self._contents(full_commit, path)
        if entries is None:
            return {}
        return {
            str(entry.get("name")): str(entry.get("sha") or "") for entry in entries
        }


# --- сверка ---------------------------------------------------------------


class BuiltCommit(NamedTuple):
    """Коммит образа и способ читать его объекты: из чекаута или с GitHub."""

    short: str
    full: str
    date: str
    object_id: Callable[[str], Optional[str]]
    listing: Callable[[str], dict[str, str]]


def resolve_built_commit(
    commit: str, checkout: Checkout, github: GitHub
) -> BuiltCommit:
    if checkout.has_commit(commit):
        full = checkout.full_commit(commit)
        return BuiltCommit(
            short=commit[:7],
            full=full,
            date=checkout.commit_date(full),
            object_id=lambda path: checkout.object_id(full, path),
            listing=lambda path: checkout.listing(full, path),
        )
    full, date = github.commit(commit)
    return BuiltCommit(
        short=commit[:7],
        full=full,
        date=date,
        object_id=lambda path: github.object_id(full, path),
        listing=lambda path: github.listing(full, path),
    )


def read_pin(pin_file: Path, variable: str) -> Optional[str]:
    """Значение `VARIABLE=` из .image-versions.*; None — файла или строки нет."""
    if not pin_file.is_file():
        return None
    value: Optional[str] = None
    for raw_line in pin_file.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, _, candidate = line.partition("=")
        if key.strip() == variable:
            value = candidate.strip()
    return value


def _names(names: Sequence[str]) -> str:
    shown = ", ".join(names[:NAMES_SHOWN])
    if len(names) > NAMES_SHOWN:
        shown += f" и ещё {len(names) - NAMES_SHOWN}"
    return shown


def describe_difference(path: str, built: BuiltCommit, checkout: Checkout) -> list[str]:
    """Чем каталог в чекауте отличается от каталога в коммите образа (первый уровень)."""
    try:
        before = built.listing(path)
    except Unverifiable:
        return []
    after = checkout.listing("HEAD", path)
    if not before or not after:
        return []
    changed = sorted(
        name for name in before if name in after and before[name] != after[name]
    )
    only_checkout = sorted(name for name in after if name not in before)
    only_image = sorted(name for name in before if name not in after)
    lines = []
    if changed:
        lines.append(f"изменены: {_names(changed)}")
    if only_checkout:
        lines.append(f"есть только в чекауте: {_names(only_checkout)}")
    if only_image:
        lines.append(f"есть только в коммите образа: {_names(only_image)}")
    return lines


def check(root: Path, manifest_path: Path, image_tag: str, github: GitHub) -> int:
    try:
        manifest = gen_build_matrix.load_manifest(manifest_path)
    except (OSError, ValueError, gen_build_matrix.yaml.YAMLError) as error:
        raise Misconfigured(f"манифест {manifest_path} не читается: {error}") from error
    targets = gen_build_matrix.services_with_sources(manifest)
    checkout = Checkout(root)
    head = checkout.head()

    print(
        f"🔎 preflight #5286: образы с полем sources против чекаута {head[:7]} "
        f"(.image-versions.{image_tag})"
    )
    if not targets:
        print(
            "ℹ️  preflight #5286: в манифесте нет сервисов с полем sources — сверять нечего"
        )
        return 0

    stale = 0
    unverifiable = 0
    fresh = 0
    for pi_name, service, variable, sources in targets:
        pin_file = root / "docker" / pi_name / f".image-versions.{image_tag}"
        pin = read_pin(pin_file, variable)
        label = f"{service}: {variable}={pin if pin is not None else '<нет>'}"
        try:
            if pin is None:
                raise Unverifiable(
                    f"в docker/{pi_name}/.image-versions.{image_tag} нет строки {variable}= — "
                    f"неизвестно, какой образ встанет на плату"
                )
            match = PIN_RE.match(pin)
            if not match:
                raise Unverifiable(
                    f"пин {variable}={pin} без коммита сборки (ожидался вид {image_tag}-<коммит>) — "
                    f"из каких исходников собран образ, по нему не узнать"
                )
            built = resolve_built_commit(match.group("commit"), checkout, github)
            differing = []
            for path in sources:
                head_id = checkout.object_id("HEAD", path)
                if head_id is None:
                    raise Misconfigured(
                        f"pis.{pi_name}.services.{service}.sources: пути {path} в чекауте {head[:7]} нет"
                    )
                built_id = built.object_id(path)
                if built_id != head_id:
                    differing.append((path, built_id, head_id))
        except Unverifiable as problem:
            unverifiable += 1
            print(f"   ❓ {label} — {problem}")
            print(
                f"::error title={TITLE}::образ {service} ({variable}={pin if pin is not None else '<нет>'}): "
                f"не удалось сверить исходники образа с чекаутом {head[:7]} — {problem}. "
                f"Деплой остановлен до ssh: на платах ничего не тронуто"
            )
            continue

        when = f" от {built.date}" if built.date else ""
        if not differing:
            fresh += 1
            print(
                f"   ✅ {label} — {', '.join(sources)} в коммите образа {built.short}{when} "
                f"и в чекауте совпадает"
            )
            continue

        stale += 1
        paths = ", ".join(path for path, _, _ in differing)
        print(
            f"   ❌ {label} — образ собран из коммита {built.short}{when}, в чекауте другое содержимое: {paths}"
        )
        for path, built_id, head_id in differing:
            if built_id is None:
                print(f"      {path}: в коммите образа этого пути ещё нет")
                continue
            print(
                f"      {path}: в коммите образа {built_id[:12]}, в чекауте {head_id[:12]}"
            )
            for line in describe_difference(path, built, checkout):
                print(f"      {line}")
        print(
            f"::error title={TITLE}::образ {service} ({variable}={pin}) собран из коммита {built.short}{when}, "
            f"а {paths} в выкатываемом чекауте {head[:7]} уже другой. Часть сервиса придёт из чекаута "
            f"(тома compose), часть — из образа: такая пара может не подняться. Сначала сборка образа с этой "
            f"ветки (L: Build Single Service, pi_type={pi_name}, service={service}), затем деплой. "
            f"Деплой остановлен до ssh: на платах ничего не тронуто"
        )

    if stale or unverifiable:
        print(
            f"❌ preflight #5286: FAIL — образов из других исходников {stale}, не удалось сверить "
            f"{unverifiable}, совпало {fresh}"
        )
        return 1
    print(
        f"✅ preflight #5286: образов с полем sources {fresh}, все собраны из исходников чекаута"
    )
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    parser.add_argument(
        "--image-tag",
        default=os.environ.get("IMAGE_TAG", ""),
        help="суффикс файла пинов: dev, latest, test (по умолчанию $IMAGE_TAG)",
    )
    parser.add_argument("--repo-root", type=Path, default=REPO_ROOT)
    parser.add_argument("--manifest", type=Path, default=None)
    args = parser.parse_args(argv)
    if not args.image_tag:
        print(
            "usage: check_image_sources.py --image-tag <dev|latest|test> (или $IMAGE_TAG)",
            file=sys.stderr,
        )
        return 2

    root = args.repo_root.resolve()
    manifest_path = args.manifest or root / "docker" / "build-manifest.yaml"
    github = GitHub(
        api_url=os.environ.get("GITHUB_API_URL") or DEFAULT_API_URL,
        repository=os.environ.get("GITHUB_REPOSITORY") or DEFAULT_REPOSITORY,
        token=os.environ.get("GITHUB_TOKEN") or os.environ.get("GH_TOKEN") or "",
    )
    try:
        return check(root, manifest_path, args.image_tag, github)
    except Misconfigured as problem:
        print(
            f"::error title={TITLE}::сверка не проведена — {problem}. Деплой остановлен до ssh"
        )
        return 2


if __name__ == "__main__":
    sys.exit(main())
