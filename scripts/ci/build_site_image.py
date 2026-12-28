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
2. Собирает цепочку `scripts/build/build.py … --platform linux/amd64` того же коммита: базу `ros2-zenoh`, образ
   сообщений и службу. Теги получают хвост `-amd64` (#5576). База — по хешу своих входов, как у баз робота
   (#6657): генератор коммита называет тег `ros2-zenoh-<distro>-in-<хеш12>-amd64`. Такой тег уже в реестре —
   база с этими входами собрана: скрипт её не собирает, а переводит на неё плавающие теги `-amd64`
   (`scripts/ci/point_base_tags.py`, те же байты манифеста). Тега нет — база собирается и получает его. Так
   правка `docker/base/Dockerfile.ros2-zenoh` даёт консоли новую базу, а не ту, что осталась в реестре от прежней
   сборки (19.12.2026 образ консоли на Lyrical дважды молча собрался на старой базе: без окружения pip, #6378, и
   без обёртки `ros2`, #6392), откат правки — прежнюю. А повтор сборки не ставит под консоль базу из свежего apt,
   когда кеш сборки пропал: `rmw_zenoh` у консоли и у плат робота должен совпадать. Коммит старше #6657 (тега
   входов генератор не называет) — база собирается каждый раз, как раньше. `--rebuild-base` собирает базу заново,
   без кеша (`build.py … --no-cache`), и при теге входов в реестре — новый upstream. `--keep-base` оставляет базу
   из реестра — на случай, когда пересобрать её нечем (нет сети).
3. Сверяет дайджесты тегов робота до и после сборки. Изменился хоть один — отказ: образы робота под linux/arm64
   и кеш их сборок этой сборке не принадлежат.
4. Проверяет образ без запуска службы: архитектура, Caddy, импорт узла консоли и его зависимостей. И метку
   отпечатка входов `rob-box.source-hash` (#6302): по ней шаг выкатки узнаёт, та же ли консоль по содержимому.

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
import time
import urllib.error
import urllib.request
from datetime import datetime, timedelta
from pathlib import Path
from typing import NamedTuple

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
# Из дерева коммита (#6657): генератор называет тег базы по хешу входов, второй скрипт переводит на него плавающие теги.
GENERATOR = "scripts/ci/gen_build_matrix.py"
POINT_TAGS = "scripts/ci/point_base_tags.py"
BUILD_MANIFEST = "docker/build-manifest.yaml"
# Что делать с базой. BASE_BY_INPUTS — не собирать, если образ её входов уже в реестре; BASE_BUILD — собрать в любом
# случае и без кеша (--rebuild-base); BASE_KEEP — не трогать (--keep-base, тег базы в реестре есть).
BASE_BY_INPUTS = "inputs"
BASE_BUILD = "build"
BASE_KEEP = "keep"
# Паузы между попытками собрать службу. 27–28.12 на сети упали две сборки из сорока: GitHub не отдал ядро, Docker Hub
# ответил 502 — а образа консоли потом хватится выкатка. Готовые слои второй раз не собираются.
SERVICE_PAUSES_S = (30, 90)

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
    "rob_box_nav_common.motion_halt",
    "rob_box_dialog_host.command_intent",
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
# Метки отпечатка входов (#6302): ставят последние строки docker/site/quest/Dockerfile, значение считает
# scripts/build/build.py по группам source_hash записи quest в docker/build-manifest.yaml. По отпечатку шаг выкатки
# «консоль следует за чекаутом» узнаёт, та же ли консоль по содержимому; образ без него шаг прежним не сочтёт.
FINGERPRINT_LABEL = "rob-box.source-hash"
DISTRO_LABEL = "rob-box.ros-distro"
FINGERPRINT_PATTERN = re.compile(r"^[0-9a-f]{64}$")
SMOKE_SCRIPT = (
    r"""
echo "arch $(uname -m)"
echo "caddy $(caddy version 2>/dev/null | cut -d' ' -f1)"
echo "rmw_zenoh $(dpkg-query -W -f='${Version}' "ros-${ROS_DISTRO:-lyrical}-rmw-zenoh-cpp" 2>/dev/null)"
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
    """Имя тега службы под платформу площадки: `quest-lyrical-dev-b8462e5-amd64`."""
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


class BaseOutcome(NamedTuple):
    """Что сделал запуск с базой.

    `action`: "built" — собрал; "inputs" — не собирал, образ её входов уже лежал в реестре, плавающие теги смотрят на
    него; "kept" — не трогал. `inputs_tag` — тег базы по хешу входов; пусто — коммит старше #6657.
    """

    action: str
    inputs_tag: str = ""


def base_mode(keep_base: bool, rebuild_base: bool, base_in_registry: bool) -> str:
    """Что делать с базой при сборке службы. Без базы службу не собрать: --keep-base действует, только когда тег базы
    в реестре есть."""
    if keep_base and base_in_registry:
        return BASE_KEEP
    return BASE_BUILD if rebuild_base else BASE_BY_INPUTS


def split_image(image: str) -> tuple[str, str]:
    """`<реестр>/<репозиторий>:<тег>` → (репозиторий, тег)."""
    repository, _, tag = image.partition("/")[2].rpartition(":")
    return repository, tag


def base_report(
    name: str, before: str | None, after: str | None, outcome: BaseOutcome
) -> str:
    """Что стало с базой за этот запуск — одной строкой для журнала и итога.

    Другой дайджест после сборки — не ошибка: так и должно быть после правки Dockerfile базы. Но он же получится, если
    кеш сборки пропал и база собралась заново из свежих пакетов apt, — поэтому строка называет оба дайджеста.
    """
    image = f"`{BASE_REPOSITORY}:{name}`"
    inputs = f"`{outcome.inputs_tag}`"
    if outcome.action == "kept":
        return f"База {image}: не собиралась, в реестре `{after}`"
    if outcome.action == "inputs":
        if before == after:
            return f"База {image}: не собиралась — образ её входов {inputs} уже в реестре, `{after}`"
        return (
            f"База {image}: не собиралась — переведена на образ её входов {inputs}: "
            f"было `{before}`, стало `{after}`"
        )
    tail = f"; тег входов {inputs}" if outcome.inputs_tag else ""
    if before is None:
        return f"База {image}: собрана этим запуском, `{after}`{tail}"
    if before == after:
        return f"База {image}: не изменилась (сборка по кешу), `{after}`{tail}"
    return f"База {image}: пересобрана — было `{before}`, стало `{after}`{tail}"


def rmw_version(output: str) -> str:
    """Версия пакета rmw_zenoh в образе по выводу проверки; пусто — пакет себя не назвал.

    Не условие годности образа, а справка для оператора: ключи тем на проводе зависят от версии rmw_zenoh
    (Humble 0.1.x пишет `TypeHashNotSupported`, Lyrical 0.10.9 — хеш типа и второй ключ `…/_buf_cpu`, #6409),
    а база ставит ту версию, что была в apt в час сборки. У консоли и у плат робота она должна совпадать.
    """
    for line in output.splitlines():
        parts = line.split()
        if len(parts) == 2 and parts[0] == "rmw_zenoh":
            return parts[1]
    return ""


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


def fingerprint_failures(labels: dict[str, str] | None, ros_distro: str) -> list[str]:
    """Что не так с метками отпечатка входов образа; пусто — в порядке."""
    labels = labels or {}
    failures = []
    fingerprint = labels.get(FINGERPRINT_LABEL, "")
    if not FINGERPRINT_PATTERN.match(fingerprint):
        failures.append(
            f"нет отпечатка входов в метке {FINGERPRINT_LABEL} (там {fingerprint!r}): образ собран из Dockerfile без "
            "метки или сборка не передала SOURCE_HASH — шаг выкатки такую консоль прежней не сочтёт. "
            "Образ из реестра старше метки — пересоберите: --rebuild"
        )
    distro = labels.get(DISTRO_LABEL, "")
    if distro != ros_distro:
        failures.append(f"метка {DISTRO_LABEL}: {distro!r}, а сборка под {ros_distro!r}")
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


def base_inputs(tree: Path, ros_distro: str) -> tuple[str, list[str]]:
    """Образ базы по хешу её входов и плавающие теги — от генератора дерева коммита (#6657).

    ("", []) — коммит старше тега входов: генератор его не называет, и базу остаётся собрать.
    """
    output = run(
        [
            sys.executable,
            GENERATOR,
            "--manifest",
            BUILD_MANIFEST,
            "--mode",
            "base",
            "--ros-distro",
            ros_distro,
            "--platform",
            PLATFORM,
        ],
        cwd=tree,
        capture=True,
    )
    entries = json.loads(output).get(BASE_FAMILY) or []
    if not entries:
        raise SiteImageError(f"генератор коммита не называет базу {BASE_FAMILY}: {GENERATOR} --mode base")
    entry = entries[0]
    floating = [line for line in entry.get("floating_tags", "").splitlines() if line]
    return entry.get("image", ""), floating


def prepare_base(
    tree: Path, registry: str, ros_distro: str, mode: str, base_command: list[str]
) -> BaseOutcome:
    """База перед службой: собрать или поставить плавающие теги на образ тех же входов, что уже лежит в реестре."""
    if mode == BASE_KEEP:
        return BaseOutcome("kept")
    image, floating = base_inputs(tree, ros_distro)
    inputs_tag = split_image(image)[1] if image else ""
    if mode == BASE_BY_INPUTS and image and registry_digest(registry, *split_image(image)):
        print(f"Образ входов базы уже в реестре ({image}) — сборка базы не нужна", flush=True)
        output = run(
            [sys.executable, POINT_TAGS, "--image", image, *floating, "--registry-url", f"http://{registry}"],
            cwd=tree,
            capture=True,
        )
        print(output, end="", flush=True)
        return BaseOutcome("inputs", inputs_tag)
    # --rebuild-base собирает без кеша: иначе build.py с пропуском по входам (#6665) не стал бы собирать
    # вовсе, а с кешем те же слои apt вернулись бы как были.
    run([*base_command, "--no-cache"] if mode == BASE_BUILD else base_command, cwd=tree)
    return BaseOutcome("built", inputs_tag)


def build_service(command: list[str], tree: Path) -> None:
    """Служба; не собралась — ещё раз после паузы."""
    for pause in SERVICE_PAUSES_S:
        try:
            run(command, cwd=tree)
            return
        except SiteImageError as error:
            print(f"::warning::{error}. Ещё раз через {pause} с", flush=True)
            time.sleep(pause)
    run(command, cwd=tree)


def build(
    repo_root: Path,
    commit: str,
    tag: str,
    registry: str,
    ros_distro: str,
    mode: str,
) -> BaseOutcome:
    """Сборка из временного рабочего дерева на коммите тега. Дерево убирается при любом исходе.

    База идёт первой и из того же дерева: её Dockerfile — часть коммита, как и исходники службы.
    """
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
            base_command = [*builder, "base", BASE_FAMILY, *common]
            outcome = prepare_base(tree, registry, ros_distro, mode, base_command)
            build_service([*builder, "service", SERVICE, "--docker-tag", tag, *common], tree)
            return outcome
        finally:
            subprocess.run(  # noqa: S603
                ["git", "worktree", "remove", "--force", str(tree)],
                cwd=repo_root,
                check=False,
            )


def image_labels(image: str) -> dict[str, str]:
    """Метки образа (после smoke он уже скачан); нет меток — пустой словарь."""
    output = run(["docker", "image", "inspect", "--format", "{{json .Config.Labels}}", image], capture=True)
    return json.loads(output.strip() or "null") or {}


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


# ── уборка диска ──────────────────────────────────────────────────────────────────────────────

# Сколько дней образ консоли лежит на диске сборочной машины. Выкатка набора и откат на прежний берут консоль отсюда
# (#6743), поэтому неделю они лежат; без уборки за неделю набралось 85 образов, 7,5 ГБ, при диске, занятом на 91 %.
KEEP_LOCAL_DAYS = 7


def stale_images(listing: str, used: set[str], now: datetime) -> list[str]:
    """Образы консоли старше KEEP_LOCAL_DAYS, из которых не создан ни один контейнер.

    `listing` — строки «имя, ID, время создания» через табуляцию; `used` — имена и ID образов контейнеров.
    """
    stale = []
    for line in listing.splitlines():
        name, image_id, created = line.split("\t")
        # Время docker: «2026-12-20 06:33:00 +0300 MSK» — имя пояса лишнее.
        age = now - datetime.strptime(created[:25], "%Y-%m-%d %H:%M:%S %z")
        if age > timedelta(days=KEEP_LOCAL_DAYS) and not used & {name, image_id}:
            stale.append(name)
    return stale


def drop_stale_images() -> None:
    """Старые образы консоли — с диска. Сбой уборки сборку не красит: останется следующей."""
    names = f"*/{REPOSITORY}:{SERVICE}-*-{arch_of(PLATFORM)}"
    row = "{{.Repository}}:{{.Tag}}\t{{.ID}}\t{{.CreatedAt}}"
    try:
        listing = run(
            ["docker", "image", "ls", "--no-trunc", "--filter", f"reference={names}", "--format", row], capture=True
        )
        containers = run(["docker", "ps", "--all", "--quiet"], capture=True).split()
        used = ""
        if containers:
            used = run(["docker", "inspect", "--format", "{{.Image}} {{.Config.Image}}", *containers], capture=True)
        stale = stale_images(listing, set(used.split()), datetime.now().astimezone())
        if stale:
            run(["docker", "image", "rm", *stale])
    except SiteImageError as error:
        print(f"::warning::старые образы консоли остались на диске: {error}", flush=True)


# ── порядок работы ────────────────────────────────────────────────────────────────────────────


def summary_text(
    tag: str,
    name: str,
    digest: str,
    built: bool,
    commit: str,
    robot_count: int,
    base_line: str,
    rmw: str,
    fingerprint: str = "",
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
            f"- {base_line}",
            (
                f"- rmw_zenoh образа: `{rmw}` — у плат робота должна быть та же версия"
                if rmw
                else "- rmw_zenoh образа: версия не определена — сверьте с платами робота вручную"
            ),
            f"- Теги робота до и после: {robot_count}, изменений нет",
            f"- Отпечаток входов (`{FINGERPRINT_LABEL}`): `{fingerprint}`",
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
    base = parser.add_mutually_exclusive_group()
    base.add_argument(
        "--keep-base",
        action="store_true",
        help="не пересобирать базу, если её тег уже в реестре (образ может встать на базу другого коммита)",
    )
    base.add_argument(
        "--rebuild-base",
        action="store_true",
        help="собрать базу заново, без кеша, даже если образ её входов уже в реестре (новый upstream)",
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
        base_name = base_tag(args.ros_distro)
        base_before = registry_digest(args.registry, BASE_REPOSITORY, base_name)
        built = args.rebuild or in_registry is None
        mode = base_mode(args.keep_base, args.rebuild_base, base_before is not None)
        outcome = BaseOutcome("kept")
        if built:
            outcome = build(repo_root, commit, tag, args.registry, args.ros_distro, mode)
        else:
            print(
                f"Тег уже в реестре ({in_registry}) — сборка не нужна. Пересобрать: --rebuild",
                flush=True,
            )

        digest = registry_digest(args.registry, REPOSITORY, name)
        if digest is None:
            raise SiteImageError(f"после сборки тега {REPOSITORY}:{name} в реестре нет")
        base_line = base_report(
            base_name,
            base_before,
            registry_digest(args.registry, BASE_REPOSITORY, base_name),
            outcome,
        )
        print(base_line, flush=True)
        changed = changed_tags(before, robot_digests(args.registry))
        if changed:
            raise SiteImageError(
                "теги робота изменились за время сборки (не шла ли рядом сборка робота?):\n  "
                + "\n  ".join(changed)
            )
        image = f"{args.registry}/{REPOSITORY}:{name}"
        output = smoke(image)
        print(output, flush=True)
        labels = image_labels(image)
        failures = smoke_failures(output) + fingerprint_failures(labels, args.ros_distro)
        if failures:
            raise SiteImageError("образ не прошёл проверку: " + "; ".join(failures))
    except SiteImageError as error:
        print(f"::error::{error}", flush=True)
        return 1

    drop_stale_images()
    text = summary_text(
        tag,
        name,
        digest,
        built,
        commit,
        len(before),
        base_line,
        rmw_version(output),
        fingerprint=labels.get(FINGERPRINT_LABEL, ""),
    )
    print(text, flush=True)
    if args.summary:
        with open(args.summary, "a", encoding="utf-8") as handle:
            handle.write(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
