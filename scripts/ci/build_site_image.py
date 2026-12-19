#!/usr/bin/env python3
"""Образ консоли робота `quest` под машину площадки, linux/amd64 (#5573).

    python3 scripts/ci/build_site_image.py                    # под последний коммит ветки: dev-<HEAD, 7 знаков>
    python3 scripts/ci/build_site_image.py --tag dev-b8462e5  # под названный коммит
    python3 scripts/ci/build_site_image.py --rebuild          # пересобрать, даже если тег уже в реестре

Зовёт workflow «L: Build Site Image»; так же запускается руками на сборочной машине.

Что делает:
1. Берёт тег `dev-<коммит>` (без --tag — последний коммит ветки) и находит его коммит. Исходники сборки — этот
   коммит, во временном рабочем дереве git; рабочий каталог не переключается. Тег робота с тем же коммитом не
   нужен: сборка робота образ quest не собирает (site_only, #5848), а правка только консоли её и не запускает.
2. Собирает цепочку `scripts/build/build.py … --platform linux/amd64` того же коммита: базу `ros2-zenoh`, если её
   тега под amd64 нет в реестре, образ сообщений и службу. Теги получают хвост `-amd64` (#5576).
3. Сверяет дайджесты тегов робота до и после сборки. Изменился хоть один — отказ: образы робота под linux/arm64
   и кеш их сборок этой сборке не принадлежат.
4. Проверяет образ без запуска службы: архитектура, Caddy, импорт узла консоли и его зависимостей.

Файлы `.image-versions.*` не меняет: тег площадки оператор ставит в `site.env` сам
(docs/runbooks/quest-site-probe.md).
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import tempfile
import urllib.error
import urllib.request
from pathlib import Path

SERVICE = "quest"
# База образа quest — как в docker/build-manifest.yaml (pis.sound.services.quest); сверяет тест.
BASE_FAMILY = "ros2-zenoh"
# Без --tag — последний коммит ветки. Пина в .image-versions.* у quest нет (site_only, #5848), а пины образов
# робота правку только консоли не видят: с ними образ площадки собрался бы из старого коммита.
DEFAULT_TAG_PREFIX = "dev-"
PLATFORM = "linux/amd64"
REPOSITORY = "krikz/rob_box"
BASE_REPOSITORY = "krikz/rob_box_base"
# Теги робота, которые сборка под другую платформу не должна задеть: по репозиторию — начала имён.
GUARDED_PREFIXES = {
    REPOSITORY: (SERVICE + "-", "msgs-"),
    BASE_REPOSITORY: (BASE_FAMILY + "-",),
}

TAG_PATTERN = re.compile(r"^[a-z]+-([0-9a-f]{7,40})$")
MANIFEST_TYPES = ", ".join(
    (
        "application/vnd.oci.image.index.v1+json",
        "application/vnd.docker.distribution.manifest.list.v2+json",
        "application/vnd.oci.image.manifest.v1+json",
        "application/vnd.docker.distribution.manifest.v2+json",
    )
)
# Проверка образа без запуска службы. Строка «import <модуль> OK» на каждый модуль; любая другая — отказ.
SMOKE_MODULES = (
    "rclpy",
    "rob_box_quest.quest_node",
    "rob_box_supervisor.core.state",
    "rob_box_dialog_msgs.msg",
    "cv2",
)
# Узел создаётся целиком: строка «node QuestNode OK». 13.12.2026 модуль импортировался, а конструктор падал
# (#5665) — проверка одного импорта такой образ пропускала. Сервер узел поднимает позже, в первом вызове таймера,
# поэтому порт здесь не открывается; сеть у контейнера проверки выключена (см. smoke), живой консоли он не виден.
SMOKE_NODE_OK = "node QuestNode OK"
SMOKE_NODE_SNIPPET = (
    "import rclpy; from rob_box_quest.quest_node import QuestNode; "
    "rclpy.init(); node = QuestNode(); node.destroy_node(); rclpy.shutdown()"
)
SMOKE_NODE_TIMEOUT_S = 90
SMOKE_SCRIPT = (
    r"""
echo "arch $(uname -m)"
echo "caddy $(caddy version 2>/dev/null | cut -d' ' -f1)"
source /opt/ros/${ROS_DISTRO:-lyrical}/setup.bash
for setup in /ws/install/setup.bash /workspace/install/setup.bash /ros2_ws/install/setup.bash; do
    if [ -f "$setup" ]; then source "$setup"; fi
done
for module in MODULES; do
    if python3 -c "import $module" 2>/tmp/import_error; then
        echo "import $module OK"
    else
        echo "import $module FAIL $(tail -n 1 /tmp/import_error | cut -c1-160)"
    fi
done
timeout NODE_TIMEOUT python3 -c "NODE_SNIPPET" >/tmp/node_output 2>/tmp/node_error
node_exit=$?
if [ "$node_exit" -eq 0 ]; then
    echo "NODE_OK"
else
    # Строку с PIN сеанса в журнал сборки не несём. Причина — последняя строка вида «…Error: …», иначе последняя.
    reason="$(grep -v PIN /tmp/node_error | grep -E '^[A-Za-z_][A-Za-z0-9_.]*(Error|Exception)' | tail -n 1)"
    if [ -z "$reason" ]; then reason="$(grep -v PIN /tmp/node_error | tail -n 1)"; fi
    echo "node QuestNode FAIL exit=$node_exit $(printf '%s' "$reason" | cut -c1-200)"
fi
""".replace(
        "MODULES", " ".join(SMOKE_MODULES)
    )
    .replace("NODE_TIMEOUT", str(SMOKE_NODE_TIMEOUT_S))
    .replace("NODE_SNIPPET", SMOKE_NODE_SNIPPET)
    .replace("NODE_OK", SMOKE_NODE_OK)
)


class SiteImageError(Exception):
    """Отказ с сообщением для оператора."""


# ── чистые функции ────────────────────────────────────────────────────────────────────────────


def commit_of(tag: str) -> str:
    """Коммит из тега: `dev-b8462e5` → `b8462e5`."""
    match = TAG_PATTERN.match(tag)
    if not match:
        raise SiteImageError(
            f"тег '{tag}' не вида <имя>-<коммит> (пример: dev-b8462e5). Хвост платформы не пишется: его добавит сборка"
        )
    return match.group(1)


def arch_of(platform: str) -> str:
    return platform.split("/", 1)[1]


def service_tag(tag: str, ros_distro: str, platform: str = PLATFORM) -> str:
    """Имя тега службы под платформу площадки: `quest-humble-dev-b8462e5-amd64`."""
    return f"{SERVICE}-{ros_distro}-{tag}-{arch_of(platform)}"


def base_tag(ros_distro: str, platform: str = PLATFORM) -> str:
    return f"{BASE_FAMILY}-{ros_distro}-{arch_of(platform)}"


def guarded_tags(
    repository: str, tags: list[str], platform: str = PLATFORM
) -> list[str]:
    """Теги робота в репозитории реестра: нужное начало имени и нет хвоста платформы площадки."""
    suffix = "-" + arch_of(platform)
    prefixes = GUARDED_PREFIXES.get(repository, ())
    return sorted(
        tag for tag in tags if tag.startswith(prefixes) and not tag.endswith(suffix)
    )


def changed_tags(before: dict[str, str], after: dict[str, str]) -> list[str]:
    """Теги робота, у которых после сборки другой дайджест или которых не стало."""
    return [
        f"{name}: было {digest}, стало {after.get(name) or 'нет'}"
        for name, digest in sorted(before.items())
        if after.get(name) != digest
    ]


def smoke_failures(output: str, platform: str = PLATFORM) -> list[str]:
    """Что не так в выводе проверки образа; пусто — образ в порядке."""
    lines = [line.strip() for line in output.splitlines() if line.strip()]
    failures = []
    machine = {"amd64": "x86_64", "arm64": "aarch64"}.get(
        arch_of(platform), arch_of(platform)
    )
    if f"arch {machine}" not in lines:
        failures.append(
            f"архитектура не {machine}: {[line for line in lines if line.startswith('arch')]}"
        )
    if not any(re.match(r"^caddy v\d", line) for line in lines):
        failures.append("Caddy не назвал версию")
    for module in SMOKE_MODULES:
        if f"import {module} OK" not in lines:
            failures.append(f"не импортируется {module}")
    if SMOKE_NODE_OK not in lines:
        reported = [line for line in lines if line.startswith("node QuestNode")]
        failures.append(
            "узел QuestNode не создаётся" + (f": {reported[-1]}" if reported else "")
        )
    return failures


# ── реестр ────────────────────────────────────────────────────────────────────────────────────


def registry_tags(registry: str, repository: str) -> list[str]:
    try:
        url = f"http://{registry}/v2/{repository}/tags/list"
        with urllib.request.urlopen(url, timeout=20) as response:  # noqa: S310
            return json.loads(response.read().decode("utf-8")).get("tags") or []
    except urllib.error.HTTPError as error:
        if error.code == 404:  # репозитория в реестре ещё нет
            return []
        raise SiteImageError(
            f"реестр {registry}: список тегов {repository} — HTTP {error.code}"
        ) from error
    except (urllib.error.URLError, OSError) as error:
        raise SiteImageError(f"реестр {registry} не отвечает: {error}") from error


def registry_digest(registry: str, repository: str, tag: str) -> str | None:
    """Дайджест манифеста тега; None — тега в реестре нет."""
    request = urllib.request.Request(  # noqa: S310
        f"http://{registry}/v2/{repository}/manifests/{tag}",
        method="HEAD",
        headers={"Accept": MANIFEST_TYPES},
    )
    try:
        with urllib.request.urlopen(request, timeout=20) as response:  # noqa: S310
            return response.headers.get("Docker-Content-Digest")
    except urllib.error.HTTPError as error:
        if error.code == 404:
            return None
        raise SiteImageError(
            f"реестр {registry}: тег {repository}:{tag} — HTTP {error.code}"
        ) from error
    except (urllib.error.URLError, OSError) as error:
        raise SiteImageError(f"реестр {registry} не отвечает: {error}") from error


def robot_digests(registry: str, platform: str = PLATFORM) -> dict[str, str]:
    """Дайджесты тегов робота, которые сборка под платформу площадки не должна задеть."""
    digests = {}
    for repository in GUARDED_PREFIXES:
        for tag in guarded_tags(
            repository, registry_tags(registry, repository), platform
        ):
            digest = registry_digest(registry, repository, tag)
            if digest:
                digests[f"{repository}:{tag}"] = digest
    return digests


# ── команды ───────────────────────────────────────────────────────────────────────────────────


def shown(command: list[str]) -> str:
    """Команда одной строкой для журнала: многострочный аргумент (сценарий проверки) заменён пометкой."""
    return " ".join(
        f"<сценарий, строк: {len(part.splitlines())}>" if "\n" in part else part
        for part in command
    )


def run(command: list[str], cwd: Path | None = None, capture: bool = False) -> str:
    """Команда с понятным отказом. Вывод сборки идёт в журнал как есть; с capture — возвращается."""
    print("+ " + shown(command), flush=True)
    result = subprocess.run(
        command, cwd=cwd, text=True, stdout=subprocess.PIPE if capture else None
    )  # noqa: S603
    if result.returncode != 0:
        raise SiteImageError(
            f"команда завершилась с кодом {result.returncode}: {shown(command)}"
        )
    return result.stdout if capture else ""


def head_tag(repo_root: Path) -> str:
    """Тег по умолчанию — последний коммит ветки: `dev-<коммит, не короче 7 знаков>`."""
    result = subprocess.run(  # noqa: S603
        ["git", "rev-parse", "--short=7", "HEAD"],
        cwd=repo_root,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    short = result.stdout.strip()
    if result.returncode != 0 or not short:
        raise SiteImageError(
            "последний коммит ветки не найден (git rev-parse HEAD). Назовите коммит: --tag dev-<коммит>"
        )
    return DEFAULT_TAG_PREFIX + short


def resolve_commit(repo_root: Path, short: str) -> str:
    result = subprocess.run(  # noqa: S603
        ["git", "rev-parse", "--verify", "--quiet", f"{short}^{{commit}}"],
        cwd=repo_root,
        text=True,
        stdout=subprocess.PIPE,
    )
    if result.returncode != 0 or not result.stdout.strip():
        raise SiteImageError(
            f"коммита {short} нет в этом клоне. Нужна полная история (actions/checkout с fetch-depth: 0) "
            "или `git fetch origin develop`"
        )
    return result.stdout.strip()


def build(
    repo_root: Path,
    commit: str,
    tag: str,
    registry: str,
    ros_distro: str,
    need_base: bool,
) -> None:
    """Сборка из временного рабочего дерева на коммите тега. Дерево убирается при любом исходе."""
    with tempfile.TemporaryDirectory(prefix="site-image-") as holder:
        tree = Path(holder) / "src"
        run(["git", "worktree", "add", "--detach", str(tree), commit], cwd=repo_root)
        try:
            builder = [sys.executable, "scripts/build/build.py"]
            common = [
                "--platform",
                PLATFORM,
                "--registry",
                registry,
                "--ros-distro",
                ros_distro,
                "--push",
            ]
            if need_base:
                run([*builder, "base", BASE_FAMILY, *common], cwd=tree)
            run([*builder, "service", SERVICE, "--docker-tag", tag, *common], cwd=tree)
        finally:
            subprocess.run(  # noqa: S603
                ["git", "worktree", "remove", "--force", str(tree)],
                cwd=repo_root,
                check=False,
            )


def smoke(image: str) -> str:
    run(["docker", "pull", "--quiet", "--platform", PLATFORM, image])
    return run(
        [
            "docker",
            "run",
            "--rm",
            # Без сети: проверка создаёт узел, и он не должен увидеть роутер живой консоли или робота.
            "--network",
            "none",
            "--platform",
            PLATFORM,
            "--entrypoint",
            "bash",
            image,
            "-c",
            SMOKE_SCRIPT,
        ],
        capture=True,
    )


# ── порядок работы ────────────────────────────────────────────────────────────────────────────


def summary_text(
    tag: str, name: str, digest: str, built: bool, commit: str, robot_count: int
) -> str:
    arch = arch_of(PLATFORM)
    return "\n".join(
        [
            f"## Образ площадки `{SERVICE}` под {PLATFORM}",
            "",
            f"- Тег: `{REPOSITORY}:{name}`",
            f"- Дайджест: `{digest}`",
            f"- Исходники: коммит `{commit[:9]}` (тег `{tag}`)",
            f"- {'Собран этим запуском' if built else 'Уже лежал в реестре, сборки не было'}",
            f"- Теги робота до и после: {robot_count}, изменений нет",
            "",
            "Для `site.env` площадки:",
            "",
            "```",
            f"QUEST_TAG={tag}-{arch}",
            f"QUEST_PLATFORM={PLATFORM}",
            "```",
            "",
        ]
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument(
        "--tag",
        default="",
        help="тег dev-<коммит>, например dev-b8462e5; пусто — последний коммит ветки",
    )
    parser.add_argument(
        "--rebuild",
        action="store_true",
        help="пересобрать, даже если тег уже в реестре",
    )
    parser.add_argument(
        "--registry", default=os.environ.get("BUILD_LOCAL_REGISTRY", "localhost:5000")
    )
    parser.add_argument("--ros-distro", default=os.environ.get("ROS_DISTRO", "lyrical"))
    parser.add_argument(
        "--summary",
        default="",
        help="файл, в конец которого дописать итог (GITHUB_STEP_SUMMARY)",
    )
    args = parser.parse_args(argv)

    repo_root = Path(__file__).resolve().parents[2]
    try:
        tag = args.tag.strip() or head_tag(repo_root)
        commit = resolve_commit(repo_root, commit_of(tag))
        name = service_tag(tag, args.ros_distro)
        print(
            f"Тег: {tag}; коммит {commit[:9]}; тег площадки: {REPOSITORY}:{name}",
            flush=True,
        )

        in_registry = registry_digest(args.registry, REPOSITORY, name)
        before = robot_digests(args.registry)
        built = args.rebuild or in_registry is None
        if built:
            need_base = (
                registry_digest(
                    args.registry, BASE_REPOSITORY, base_tag(args.ros_distro)
                )
                is None
            )
            build(repo_root, commit, tag, args.registry, args.ros_distro, need_base)
        else:
            print(
                f"Тег уже в реестре ({in_registry}) — сборка не нужна. Пересобрать: --rebuild",
                flush=True,
            )

        digest = registry_digest(args.registry, REPOSITORY, name)
        if digest is None:
            raise SiteImageError(f"после сборки тега {REPOSITORY}:{name} в реестре нет")
        changed = changed_tags(before, robot_digests(args.registry))
        if changed:
            raise SiteImageError(
                "теги робота изменились за время сборки (не шла ли рядом сборка робота?):\n  "
                + "\n  ".join(changed)
            )
        output = smoke(f"{args.registry}/{REPOSITORY}:{name}")
        print(output, flush=True)
        failures = smoke_failures(output)
        if failures:
            raise SiteImageError("образ не прошёл проверку: " + "; ".join(failures))
    except SiteImageError as error:
        print(f"::error::{error}", flush=True)
        return 1

    text = summary_text(tag, name, digest, built, commit, len(before))
    print(text, flush=True)
    if args.summary:
        with open(args.summary, "a", encoding="utf-8") as handle:
            handle.write(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
