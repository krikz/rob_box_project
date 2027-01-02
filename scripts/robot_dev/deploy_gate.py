#!/usr/bin/env python3
"""Проверки до и после выкатки «L: Deploy and Verify» на робота (staging). Только чтение.

Запуск из клона репозитория на ПК площадки:

    python scripts/robot_dev/deploy_gate.py pre [номер PR ...]   # можно ли запускать выкатку
    python scripts/robot_dev/deploy_gate.py post [коммит]        # как легла выкатка
    python scripts/robot_dev/deploy_gate.py pre --lyrical-build RUN_ID [--frozen FULL_SHA] [--switched ФАЙЛ ...]

Для первого испытания (#6302) `pre --lyrical-build` вместо проверок develop (2, 6) сверяет успешную
сборку feature/lyrical, CI коммита сборки и пины всех трёх плат. Между сборкой и чекаутом допускается
только смена пинов. Для замороженной выкатки укажите --frozen с полным SHA чекаута после пинов:
проверяется ветка trial/lyrical-<7 знаков коммита сборки>. Проверки плат и диалога те же.
Новое чувство включают в готовом наборе: один ключ - одна правка и выкатка (docs/runbooks/new-senses.md). Файл с этим
ключом назовите сами: --switched docker/sound/.env. Допуск напечатает, какой ключ повёрнут, и откажет, если в файле
поменялось что-то ещё, если файл лежит в образе или если он не менялся вовсе.
Это не запуск и не замена допуска из runbook:
готовность шлема и стенда, предзагрузка и точка возврата проверяются отдельно.

«pre» проверяет:
  1. Названные PR влиты.
  2. Прогоны CI на вершине develop завершены и зелёные (коммиты «[skip ci]» с тегами образов пропускает).
     Прогон события pull_request, который ждёт одобрения (action_required), не причина отказа: он не шёл.
  3. На Main Pi нет /tmp/hil.lock (идёт стенд HIL — выкатка запрещена).
  4. На трёх платах нет контейнеров unhealthy, starting, Restarting, Dead, Paused.
  5. Живого диалога нет: за 5 минут робот не начинал говорить (Loki, `SpeechEvent started`).
  6. Какой код образов влит в develop после сборки образов (справка). Выкатка берёт вершину develop целиком,
     но код в образах — от коммита сборки (теги dev-<sha>); такой код попадёт на робота только с новой сборкой.
     Причина отказа — коммит, где вместе правлены код образа и файлы платы из чекаута (конфиги, compose): выкатка
     привезла бы только вторую половину (18.12.2026: `about` в tool_catalog.json без mcp, который его знает).
Итог — «МОЖНО» (код 0) или «НЕЛЬЗЯ» с причинами (код 1).

«post» по каждой плате печатает коммит чекаута, контейнеры не в норме; Sound Pi — приветствие при старте;
Main Pi — замок стенда. Итог — «замечаний нет» (код 0) или замечания (код 1).

Переменные окружения:
  DEPLOY_GATE_SSH_MAIN, DEPLOY_GATE_SSH_VISION, DEPLOY_GATE_SSH_SOUND
      цели ssh (по умолчанию ros2@10.1.1.10, ros2@10.1.1.11, ros2@10.1.1.12);
  DEPLOY_GATE_SSH_OPTIONS
      опции ssh через пробел (по умолчанию «-o BatchMode=yes -o ConnectTimeout=30»). На ПК площадки,
      где ~/.ssh/config ведёт к платам через katana, прямой путь: «-o ProxyJump=none -o ProxyCommand=none»;
  DEPLOY_GATE_LOKI      адрес Loki (по умолчанию http://192.168.2.122:3100);
  DEPLOY_GATE_REPO      репозиторий GitHub для gh (по умолчанию krikz/rob_box_project).
Нужны: git, gh (с входом), ssh-ключ к платам.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import datetime
import json
import os
import re
import shlex
import subprocess
import sys
import urllib.parse
import urllib.request
from pathlib import Path

ROLES = ("main", "vision", "sound")
DEFAULT_TARGETS = {
    "main": "ros2@10.1.1.10",
    "vision": "ros2@10.1.1.11",
    "sound": "ros2@10.1.1.12",
}
GOOD_CONCLUSIONS = {"success", "skipped", "neutral"}
# Прогон не шёл, а ждёт одобрения в GitHub. 16.12: CodeQL и Defender на релизном PR develop → main
# (событие pull_request) ждали одобрения, и гейт отказывал в выкатке при зелёном develop.
WAITING_APPROVAL = "action_required"
BAD_STATUS_MARKS = ("unhealthy", "starting")
BAD_STATUS_PREFIXES = ("Restarting", "Dead", "Paused", "Removal")
DIALOG_WINDOW_MINUTES = 5
# Пути, правки в которых меняют образы (код ROS-пакетов и Dockerfile). Конфиги и скрипты в docker/<плата>/
# монтируются из чекаута и приедут выкаткой без сборки.
IMAGE_PATHS = (
    "src",
    "docker/build-manifest.yaml",
    ":(glob)docker/**/Dockerfile*",
    ":(glob)docker/**/requirements*.txt",
)
#: Каталоги плат: файлы под ними, кроме Dockerfile, requirements и тегов образов, приезжают на плату чекаутом.
BOARD_DIRS = ("docker/main/", "docker/vision/", "docker/sound/")
TAG_SUBJECT = re.compile(r"^ci:\s*(?P<pi>\w+) SHA tags → dev-(?P<sha>[0-9a-f]{7,40})")
#: Строка настройки: «КЛЮЧ=значение» в .env, «ключ: значение» в YAML. Отступ YAML - часть ключа.
KEY_LINE = re.compile(r"^(?P<key>\s*[A-Za-z_][\w.-]*)\s*[=:](?P<value>.*)$")
REPO_DIR = Path(__file__).resolve().parents[2]


# ---------------------------------------------------------------- чистые функции (покрыты тестами)


def classify_containers(rows: list[tuple[str, str]]) -> dict[str, list[str]]:
    """Строки `docker ps -a` (имя, статус) → healthy / без проверки здоровья / остановленные / плохие."""
    result: dict[str, list[str]] = {
        "healthy": [],
        "plain": [],
        "stopped": [],
        "bad": [],
    }
    for name, status in rows:
        if any(mark in status for mark in BAD_STATUS_MARKS) or status.startswith(
            BAD_STATUS_PREFIXES
        ):
            result["bad"].append(f"{name}: {status}")
        elif "(healthy)" in status:
            result["healthy"].append(name)
        elif status.startswith(("Exited", "Created")):
            result["stopped"].append(f"{name}: {status}")
        elif status.startswith("Up"):
            result["plain"].append(name)
        else:
            result["bad"].append(f"{name}: {status}")
    return result


def pick_ci_commit(commits: list[dict]) -> tuple[dict, list[str]]:
    """Первый сверху коммит, на котором шёл CI, и пропущенные над ним коммиты «[skip ci]»."""
    for index, commit in enumerate(commits):
        if "[skip ci]" not in commit["message"]:
            return commit, [skipped["sha"][:9] for skipped in commits[:index]]
    return commits[0], []


def image_commits_from_subjects(subjects: list[str]) -> dict[str, str]:
    """Темы коммитов «ci: sound SHA tags → dev-a4c80dd [skip ci]» → {плата: sha сборки}; берётся самая свежая."""
    found: dict[str, str] = {}
    for subject in subjects:
        match = TAG_SUBJECT.match(subject.strip())
        if match:
            found.setdefault(match.group("pi"), match.group("sha"))
    return found


def is_image_path(path: str) -> bool:
    """Правка этого файла меняет образ — те же пути, что IMAGE_PATHS."""
    name = path.rsplit("/", 1)[-1]
    in_docker = path.startswith("docker/")
    return (
        path.startswith("src/")
        or path == "docker/build-manifest.yaml"
        or (in_docker and name.startswith("Dockerfile"))
        or (in_docker and name.startswith("requirements") and name.endswith(".txt"))
    )


def is_checkout_path(path: str) -> bool:
    """Файл платы, который выкатка привозит чекаутом: конфиги и скрипты под томами, compose."""
    name = path.rsplit("/", 1)[-1]
    return (
        path.startswith(BOARD_DIRS)
        and not is_image_path(path)
        and not name.startswith(".image-versions")
    )


def parse_name_only_log(raw: str) -> list[tuple[str, list[str]]]:
    """Вывод `git log --name-only --format=@@%h %s` → [(«коммит тема», [файлы])]."""
    commits: list[tuple[str, list[str]]] = []
    for line in raw.splitlines():
        if line.startswith("@@"):
            commits.append((line[2:].strip(), []))
        elif line.strip() and commits:
            commits[-1][1].append(line.strip())
    return commits


def split_changes(commits: list[tuple[str, list[str]]]) -> list[str]:
    """Коммиты, где вместе правлены код образа и файлы платы из чекаута: без новой сборки выкатка привезёт только
    файлы из чекаута (18.12.2026: #6235 — `about` в docker/sound/config/tool_catalog.json, а mcp в образе №75 его
    не знает)."""
    found = []
    for header, files in commits:
        image = [path for path in files if is_image_path(path)]
        checkout = [path for path in files if is_checkout_path(path)]
        if image and checkout:
            found.append(
                f"{header[:90]} — код образа ({len(image)}: {image[0]}) и из чекаута ({len(checkout)}: {checkout[0]})"
            )
    return found


def switched_keys(diff: str) -> tuple[list[str], list[str]]:
    """Правка файла настроек из `git diff --unified=0` → (повёрнутые ключи словами, строки, которые не про это).

    Повёрнут - ключ уже был, на том же месте, и сменилось только значение."""
    turned: list[str] = []
    foreign: list[str] = []
    for hunk in re.split(r"(?m)^@@.*$", diff)[1:]:
        old = [line[1:] for line in hunk.splitlines() if line.startswith("-")]
        new = [line[1:] for line in hunk.splitlines() if line.startswith("+")]
        pairs = [
            (KEY_LINE.match(before), KEY_LINE.match(after))
            for before, after in zip(old, new)
        ]
        if len(old) == len(new) and all(
            before and after and before["key"] == after["key"]
            for before, after in pairs
        ):
            turned.extend(
                f"{before['key'].strip()}: {before['value'].strip()} → {after['value'].strip()}"
                for before, after in pairs
            )
        else:
            foreign.extend(old + new)
    return turned, foreign


def waits_approval(run: dict) -> bool:
    """Прогон события pull_request ждёт одобрения: проверка не шла, это не красный прогон."""
    return (
        run.get("event") == "pull_request" and run.get("conclusion") == WAITING_APPROVAL
    )


def ci_problems(runs: list[dict]) -> tuple[list[str], list[str]]:
    """Прогоны gh run list → (незавершённые, не зелёные) по именам. Ждущие одобрения PR — не в «не зелёных»."""
    unfinished = [run["name"] for run in runs if run["status"] != "completed"]
    bad = [
        f"{run['name']} -> {run['conclusion']}"
        for run in runs
        if run["status"] == "completed"
        and run["conclusion"] not in GOOD_CONCLUSIONS
        and not waits_approval(run)
    ]
    return unfinished, bad


def post_problems(role: str, output: str, expected: str) -> list[str]:
    """Вывод пробы платы после выкатки → замечания."""
    problems = []
    if expected and f"@@ checkout {expected[:9]}" not in output:
        problems.append(f"{role}: чекаут не на {expected[:9]}")
    if "not-healthy:" in output:
        problems.append(f"{role}: есть контейнеры не в норме (см. выше)")
    if role == "main" and "@@ hil lock: none" not in output:
        problems.append("main: есть /tmp/hil.lock")
    return problems


def verdict(problems: list[str], good: str, bad: str) -> tuple[str, int]:
    if not problems:
        return f"ИТОГ: {good}", 0
    return (
        "ИТОГ: " + bad + "\n" + "\n".join(f"  - {problem}" for problem in problems),
        1,
    )


# ---------------------------------------------------------------- ввод-вывод


def repository() -> str:
    return os.environ.get("DEPLOY_GATE_REPO", "krikz/rob_box_project")


def run_tool(
    arguments: list[str], timeout: int = 60, stdin_text: str | None = None
) -> tuple[int, str, str]:
    # stdin закрыт и тогда, когда передавать нечего. Гейт спрашивает три платы сразу, и три ssh с одним
    # унаследованным каналом виснут уже после ответа платы: 12 входов из 90 против 0 из 390 с закрытым (#5952).
    done = subprocess.run(
        arguments,
        input=(stdin_text or "").replace("\r\n", "\n").encode("utf-8"),
        capture_output=True,
        timeout=timeout,
    )
    return (
        done.returncode,
        done.stdout.decode("utf-8", "replace"),
        done.stderr.decode("utf-8", "replace"),
    )


def gh_json(arguments: list[str]):
    code, out, err = run_tool(["gh", *arguments])
    if code != 0:
        raise RuntimeError(f"gh {' '.join(arguments[:3])}: {err.strip()[:200]}")
    return json.loads(out)


def git(*arguments: str) -> str:
    code, out, err = run_tool(["git", "-C", str(REPO_DIR), *arguments])
    if code != 0:
        raise RuntimeError(f"git {' '.join(arguments[:2])}: {err.strip()[:200]}")
    return out


SSH_TIMEOUT_CODE = 124  # как у timeout(1): команда не уложилась в срок
SSH_ATTEMPTS = 2  # команды гейта только читают, поэтому обрыв сети переживает один повтор


def ssh(
    role: str, command: str, timeout: int = 60, stdin_text: str | None = None
) -> tuple[int, str, str]:
    target = os.environ.get(f"DEPLOY_GATE_SSH_{role.upper()}", DEFAULT_TARGETS[role])
    options = shlex.split(
        os.environ.get(
            "DEPLOY_GATE_SSH_OPTIONS", "-o BatchMode=yes -o ConnectTimeout=30"
        )
    )
    for _attempt in range(SSH_ATTEMPTS):
        try:
            return run_tool(
                ["ssh", *options, target, command],
                timeout=timeout,
                stdin_text=stdin_text,
            )
        except subprocess.TimeoutExpired:
            # 15.12 23:45Z: ssh на Main и Sound висел 60 с, Vision ответила за 1 с. Исключение роняло
            # весь шаг «платы», и отчёт не показывал, какие платы ответили. Теперь — код 124 по плате.
            continue
    return (
        SSH_TIMEOUT_CODE,
        "",
        f"ssh {target}: нет ответа за {timeout} с, попыток {SSH_ATTEMPTS}",
    )


def loki_lines(query: str, minutes: int) -> list[tuple[int, str]]:
    end = datetime.datetime.now(datetime.timezone.utc)
    start = end - datetime.timedelta(minutes=minutes)
    parameters = {
        "query": query,
        "start": str(int(start.timestamp() * 1e9)),
        "end": str(int(end.timestamp() * 1e9)),
        "limit": "10",
        "direction": "backward",
    }
    base = os.environ.get("DEPLOY_GATE_LOKI", "http://192.168.2.122:3100")
    url = f"{base}/loki/api/v1/query_range?{urllib.parse.urlencode(parameters)}"
    with urllib.request.urlopen(url, timeout=15) as response:
        result = json.loads(response.read().decode("utf-8", "replace"))
    return sorted(
        (int(stamp), line)
        for stream in result["data"]["result"]
        for stamp, line in stream["values"]
    )


# ---------------------------------------------------------------- «pre»


def check_pull_requests(numbers: list[int], problems: list[str]) -> None:
    for number in numbers:
        info = gh_json(
            [
                "pr",
                "view",
                str(number),
                "--repo",
                repository(),
                "--json",
                "state,mergedAt,title",
            ]
        )
        print(
            f"  PR #{number}: {info['state']} {info.get('mergedAt') or ''} | {info['title'][:90]}"
        )
        if info["state"] != "MERGED":
            problems.append(f"PR #{number} не влит ({info['state']})")


def check_develop_runs(problems: list[str]) -> None:
    commits = gh_json(
        [
            "api",
            f"repos/{repository()}/commits?sha=develop&per_page=8",
            "--jq",
            "[.[] | {sha: .sha, message: .commit.message}]",
        ]
    )
    head = commits[0]
    print(
        f"  вершина develop: {head['sha'][:9]} | {head['message'].splitlines()[0][:100]}"
    )
    checked, skipped = pick_ci_commit(commits)
    if skipped:
        print(
            f"  выше коммиты [skip ci]: {skipped}; прогоны смотрю у {checked['sha'][:9]}"
        )
    runs = gh_json(
        [
            "run",
            "list",
            "--repo",
            repository(),
            "--commit",
            checked["sha"],
            "--limit",
            "60",
            "--json",
            "name,status,conclusion,event",
        ]
    )
    unfinished, bad = ci_problems(runs)
    print(
        f"  прогонов: {len(runs)}, не завершено: {len(unfinished)}, не зелёных: {len(bad)}"
    )
    for name in unfinished:
        print(f"    идёт: {name}")
    for line in bad:
        print(f"    НЕ зелёный: {line}")
    for run in runs:
        if waits_approval(run):
            print(
                f"    ждёт одобрения, не шёл (не причина отказа): {run['name']} ({run['event']})"
            )
    if not runs:
        problems.append("на вершине develop нет ни одного прогона CI")
    if unfinished:
        problems.append(f"на вершине develop не завершено прогонов: {len(unfinished)}")
    if bad:
        problems.append(f"на вершине develop не зелёных прогонов: {len(bad)}")


def board_state(role: str) -> tuple[str, int, str, str]:
    command = (
        'echo "@@ lock"; ls /tmp/hil.lock 2>/dev/null && cat /tmp/hil.lock; '
        'echo "@@ ps"; docker ps -a --format "{{.Names}}|{{.Status}}"; '
        'echo "@@ df"; df -h / | tail -n 1'
    )
    code, out, err = ssh(role, command, timeout=60)
    return role, code, out, err


def check_boards(problems: list[str]) -> None:
    with concurrent.futures.ThreadPoolExecutor(max_workers=3) as pool:
        answers = list(pool.map(board_state, ROLES))
    for role, code, out, err in answers:
        if code != 0:
            problems.append(f"{role}: плата не ответила (код {code})")
            print(f"  {role}: код {code}: {err.strip()[-200:]}")
            continue
        lock_part, _, rest = out.partition("@@ ps")
        ps_part, _, df_part = rest.partition("@@ df")
        lock_text = lock_part.replace("@@ lock", "").strip()
        rows = [
            tuple(line.split("|", 1))
            for line in ps_part.strip().splitlines()
            if "|" in line
        ]
        groups = classify_containers(rows)
        print(
            f"  {role}: контейнеров {len(rows)}, healthy {len(groups['healthy'])}, без проверки здоровья "
            f"{len(groups['plain'])}, остановленных {len(groups['stopped'])}, плохих {len(groups['bad'])}; "
            f"диск: {df_part.strip()}"
        )
        for line in groups["stopped"]:
            print(f"    остановлен (не причина отказа): {line}")
        for line in groups["bad"]:
            print(f"    плохой: {line}")
        if groups["bad"]:
            problems.append(f"{role}: плохих контейнеров {len(groups['bad'])}")
        if role == "main":
            print(f"    hil.lock: {lock_text or 'нет'}")
            if lock_text:
                problems.append("на Main Pi есть /tmp/hil.lock — идёт стенд HIL")


def check_dialog(problems: list[str]) -> None:
    spoken = loki_lines(
        '{container="voice-assistant"} |= "SpeechEvent started"', DIALOG_WINDOW_MINUTES
    )
    heard = loki_lines(
        '{container="voice-assistant"} |~ "stt_attempt_metric" |~ "reason=ok"',
        DIALOG_WINDOW_MINUTES,
    )
    print(
        f"  за {DIALOG_WINDOW_MINUTES} мин: робот начинал говорить {len(spoken)} раз; "
        f"принятых на слух фраз {len(heard)}"
    )
    for stamp, line in (spoken + heard)[-4:]:
        moment = datetime.datetime.fromtimestamp(stamp / 1e9, datetime.timezone.utc)
        print(f"    {moment:%H:%M:%S} {line[-140:]}")
    if spoken:
        problems.append(
            f"идёт живой диалог: робот говорил {len(spoken)} раз за {DIALOG_WINDOW_MINUTES} мин"
        )


def check_images_vs_checkout(problems: list[str]) -> None:
    git("fetch", "origin", "develop", "--quiet")
    subjects = git(
        "log", "origin/develop", "-n", "15", "--format=%s", "--grep", "SHA tags → dev-"
    ).splitlines()
    images = image_commits_from_subjects(subjects)
    if not images:
        print("  теги образов в последних коммитах не найдены")
        return
    print(
        "  образы по платам: "
        + ", ".join(f"{pi} dev-{sha}" for pi, sha in sorted(images.items()))
    )
    for sha in sorted(set(images.values())):
        lines = git(
            "log",
            "--first-parent",
            "--format=%h %s",
            f"{sha}..origin/develop",
            "--",
            *IMAGE_PATHS,
        ).splitlines()
        lines = [line for line in lines if "[skip ci]" not in line]
        if not lines:
            print(
                f"  после сборки dev-{sha} кода образов не влито — образы и чекаут сходятся"
            )
            continue
        print(
            f"  после сборки dev-{sha} влито кода образов (на робота НЕ попадёт до новой сборки): {len(lines)}"
        )
        for line in lines[:12]:
            print(f"    {line[:120]}")
        raw = git(
            "log",
            "--first-parent",
            "--diff-merges=first-parent",
            "--name-only",
            "--format=@@%h %s",
            f"{sha}..origin/develop",
        )
        for item in split_changes(parse_name_only_log(raw)):
            problems.append(
                f"рассинхрон после сборки dev-{sha}: {item} — пересобери образы"
            )
            print(f"  РАССИНХРОН: {item}")


LYRICAL_BRANCH = "feature/lyrical"
# Ветка полной сборки → канал её пинов (`docker/<плата>/.image-versions.<канал>`, теги `<канал>-<sha7>`).
# Наборы №1–4 собирались с feature/lyrical (`test-…`); после перевода Lyrical в develop (план «Lyrical — основная
# линия», шаг 3) набор собирается с develop и пишет `dev-…`. Ветка испытания по-прежнему `trial/lyrical-<sha7>`.
TRIAL_CHANNELS = {LYRICAL_BRANCH: "test", "develop": "dev"}
TRIAL_CHECKS = {"G: Lint Code", "G: Run Tests"}


def trial_build_sha(run_id: int, run: dict) -> str:
    """Принимаем весь набор одной сборки с ветки испытания, не сборку одной службы."""
    if (
        run["name"] != "L: Build All Services"
        or run["headBranch"] not in TRIAL_CHANNELS
        or run["status"] != "completed"
        or run["conclusion"] != "success"
        or not re.fullmatch(r"[0-9a-f]{40}", run["headSha"])
    ):
        raise ValueError(f"{run_id} — не успешная полная сборка {' или '.join(TRIAL_CHANNELS)}")
    return run["headSha"]


def trial_ci_problems(runs: list[dict]) -> list[str]:
    """Успешный workflow_dispatch сборки не заменяет CI самого кода."""
    unfinished, bad = ci_problems(runs)
    passed = {
        run["name"]
        for run in runs
        if run["event"] == "push"
        and run["status"] == "completed"
        and run["conclusion"] == "success"
    }
    missing = sorted(TRIAL_CHECKS - passed)
    return (
        [f"идёт: {name}" for name in unfinished]
        + bad
        + [f"нет успешной проверки push: {name}" for name in missing]
    )


# «G: Run Tests» и «G: Lint Code» на push идут только при правке путей из своего фильтра (`on.push.paths`). Коммит
# сборки, который фильтр не задел (21.12.2026: слияние `develop` со студией, #6697; 22.12.2026: набор №8 на
# правке одного runbook — «G: Lint Code» не шёл), своего прогона не получает, и допуск стоял бы «НЕЛЬЗЯ» навсегда.
# Тогда вердикт берётся у ближайшего предка по первой линии, где прогон был: он должен быть зелёным, а между ним и
# коммитом сборки — ни одного пути под фильтр. Свой фильтр у каждой проверки — свой файл workflow.
RUN_TESTS = "G: Run Tests"
RUN_TESTS_WORKFLOW = ".github/workflows/G-Run Tests.yml"
LINT = "G: Lint Code"
CHECK_WORKFLOWS = {RUN_TESTS: RUN_TESTS_WORKFLOW, LINT: ".github/workflows/G-Lint Code.yml"}
INHERIT_DEPTH = 30


def push_paths(workflow: str) -> list[str] | None:
    """Шаблоны `on.push.paths` workflow (простой разбор YAML этого репозитория); None — фильтра нет или он чужого вида."""
    in_on = in_push = in_paths = False
    on_indent = push_indent = paths_indent = -1
    paths: list[str] = []
    for raw in workflow.splitlines():
        stripped = raw.strip()
        if not stripped or stripped.startswith("#"):
            continue
        indent = len(raw) - len(raw.lstrip())
        if in_paths:
            if indent > paths_indent and stripped.startswith("- "):
                paths.append(stripped[2:].split(" #", 1)[0].strip().strip("'\""))
                continue
            break
        if not in_on:
            if indent == 0 and stripped in ("on:", "'on':", '"on":'):
                in_on, on_indent = True, indent
            continue
        if indent <= on_indent:
            break
        if not in_push:
            if stripped == "push:":
                in_push, push_indent = True, indent
            continue
        if indent <= push_indent:
            break
        if stripped == "paths:":
            in_paths, paths_indent = True, indent
    return paths or None


def path_matches(path: str, pattern: str) -> bool:
    """Глоб GitHub: `**` — любые символы, `*` — любые, кроме `/`."""
    regex = re.escape(pattern).replace(r"\*\*", ".*").replace(r"\*", "[^/]*")
    return re.fullmatch(regex, path) is not None


def inherited_run_tests(built: str, branch: str = LYRICAL_BRANCH) -> str | None:
    """Предок `built` на `branch`, чей зелёный push-прогон «G: Run Tests» покрывает и `built`; None — нельзя."""
    return inherited_check(RUN_TESTS, built, branch)


def inherited_check(name: str, built: str, branch: str = LYRICAL_BRANCH) -> str | None:
    """Предок `built` на `branch`, чей зелёный push-прогон проверки `name` покрывает и `built`; None — нельзя."""
    workflow = CHECK_WORKFLOWS.get(name)
    if workflow is None:
        return None
    paths = push_paths(git("show", f"{built}:{workflow}"))
    if not paths or any(mark in pattern for pattern in paths for mark in "?[]!+"):
        return None
    repo = repository()
    ancestors = git("rev-list", "--first-parent", f"--max-count={INHERIT_DEPTH}", built).split()[1:]
    for sha in ancestors:
        runs = gh_json(
            [
                "run",
                "list",
                "--repo",
                repo,
                "--branch",
                branch,
                "--commit",
                sha,
                "--workflow",
                name,
                "--json",
                "status,conclusion,event",
            ]
        )
        pushed = [item for item in runs if item.get("event") == "push"]
        if not pushed:
            continue
        if not any(item.get("status") == "completed" and item.get("conclusion") == "success" for item in pushed):
            return None
        changed = git("diff", "--no-renames", "--name-only", sha, built).split()
        if any(path_matches(path, pattern) for path in changed for pattern in paths):
            return None
        return sha
    return None


def trial_pins(contents: str) -> dict[str, str]:
    pins = {}
    for row in contents.splitlines():
        if not row.strip() or row.lstrip().startswith("#"):
            continue
        name, _, value = row.partition("=")
        if not re.fullmatch(r"[A-Z][A-Z0-9_]*_TAG", name) or name in pins or not value:
            raise ValueError(f"неверный или повторный пин: {name}")
        pins[name] = value
    if not pins:
        raise ValueError("в файле нет пинов")
    return pins


def check_trial_checkout(
    built: str,
    problems: list[str],
    frozen: str | None = None,
    source: str = LYRICAL_BRANCH,
    switched: tuple[str, ...] = (),
) -> None:
    """Сверяем содержимое git, а не подписи коммитов [skip ci]. `source` — ветка полной сборки, `switched` — файлы
    плат, где после сборки намеренно повёрнут ключ."""
    channel = TRIAL_CHANNELS[source]
    branch = source if frozen is None else f"trial/lyrical-{built[:7]}"
    git("fetch", "--quiet", "origin", branch)
    head = git("rev-parse", f"origin/{branch}").strip()
    if frozen is not None and frozen != head:
        raise ValueError(f"{branch}: нужна вершина {frozen}, в git {head}")
    git("merge-base", "--is-ancestor", built, head)
    paths = {f"docker/{role}/.image-versions.{channel}" for role in ROLES}
    changed = set(git("diff", "--no-renames", "--name-only", built, head).splitlines())
    tag = f"{channel}-{built[:7]}"
    print(f"  {branch}: чекаут {head[:9]}, ждём {tag}")
    for path in switched:
        check_switched(built, head, path, path in changed, problems)
    extra = changed - paths - set(switched)
    if extra:
        problems.append(f"после сборки менялись не только пины: {sorted(extra)}")
    for path in sorted(paths):
        previous = trial_pins(git("show", f"{built}:{path}"))
        current = trial_pins(git("show", f"{head}:{path}"))
        print(f"  {path}: пинов {len(current)}, теги {sorted(set(current.values()))}")
        if current.keys() != previous.keys() or set(current.values()) != {tag}:
            problems.append(
                f"{path}: изменился состав пинов или не все пины равны {tag}"
            )


def check_switched(
    built: str, head: str, path: str, changed: bool, problems: list[str]
) -> None:
    """Названный файл приедет чекаутом, и в нём повёрнуты только ключи, которые там уже были."""
    if not is_checkout_path(path):
        problems.append(f"{path}: не файл платы из чекаута, ключ в нём не поворачивают")
    elif not changed:
        problems.append(f"{path}: назван в --switched, а после сборки не менялся")
    else:
        turned, foreign = switched_keys(
            git("diff", "--no-renames", "--unified=0", built, head, "--", path)
        )
        print(f"  {path}: повёрнуто - {'; '.join(turned) or 'ничего'}")
        if foreign or not turned:
            problems.append(f"{path}: правка не только в значении ключа: {foreign}")


def check_trial(
    run_id: int,
    problems: list[str],
    frozen: str | None,
    switched: tuple[str, ...] = (),
) -> None:
    repo = repository()
    details = gh_json(
        [
            "run",
            "view",
            str(run_id),
            "--repo",
            repo,
            "--json",
            "name,headSha,headBranch,status,conclusion",
        ]
    )
    built = trial_build_sha(run_id, details)
    source = details["headBranch"]
    print(f"  полная сборка {run_id} с {source}, исходники {built[:9]}")
    runs = gh_json(
        [
            "run",
            "list",
            "--repo",
            repo,
            "--branch",
            source,
            "--commit",
            built,
            "--limit",
            "60",
            "--json",
            "name,status,conclusion,event",
        ]
    )
    found = trial_ci_problems(runs)
    for name in sorted(TRIAL_CHECKS):
        missing = f"нет успешной проверки push: {name}"
        ran = any(item["name"] == name and item["event"] == "push" for item in runs)
        if missing not in found or ran:
            continue
        donor = inherited_run_tests(built, source) if name == RUN_TESTS else inherited_check(name, built, source)
        if donor:
            found.remove(missing)
            print(
                f"  {name}: на {built[:9]} не запускался (фильтр путей), вердикт {donor[:9]} — "
                "между ними правок под фильтр нет"
            )
    problems.extend(found)
    check_trial_checkout(built, problems, frozen, source, switched)


def command_pre(
    numbers: list[int],
    lyrical_build: int | None = None,
    frozen: str | None = None,
    switched: tuple[str, ...] = (),
) -> int:
    problems: list[str] = []
    print(
        f"проверки перед выкаткой, {datetime.datetime.now(datetime.timezone.utc):%Y-%m-%dT%H:%M:%SZ}"
    )
    steps = [("1. PR", lambda: check_pull_requests(numbers, problems))]
    if lyrical_build is not None:
        steps.append(
            (
                "2. CI и пины испытания Lyrical",
                lambda: check_trial(lyrical_build, problems, frozen, switched),
            )
        )
    else:
        steps.append(("2. CI на вершине develop", lambda: check_develop_runs(problems)))
    steps.extend(
        [
            ("3-4. платы: hil.lock и контейнеры", lambda: check_boards(problems)),
            ("5. живой диалог", lambda: check_dialog(problems)),
        ]
    )
    if lyrical_build is None:
        steps.append(("6. образы и чекаут", lambda: check_images_vs_checkout(problems)))
    for title, step in steps:
        print(title)
        try:
            step()
        except (
            Exception
        ) as error:  # noqa: BLE001 — несделанная проверка есть причина «нельзя», а не падение
            problems.append(
                f"проверка «{title}» не выполнена: {type(error).__name__}: {str(error)[:160]}"
            )
            print(f"  НЕ ВЫПОЛНЕНА: {type(error).__name__}: {str(error)[:200]}")
    text, code = verdict(problems, "МОЖНО", "НЕЛЬЗЯ")
    print(text)
    return code


# ---------------------------------------------------------------- «post»

COMMON_PROBE = r"""
echo "@@ date $(date -u +%FT%TZ)"
checkout=$(git -C ~/rob_box_project rev-parse --short=9 HEAD)
changed=$(git -C ~/rob_box_project status --short | wc -l)
echo "@@ checkout $checkout changed=$changed"
echo "@@ containers total=$(docker ps -q | wc -l)"
docker ps -a --format '{{.Names}}\t{{.Status}}' |
  grep -E 'unhealthy|starting|Exited|Restarting|Dead|Created' | sed 's/^/   not-healthy: /'
"""
PROBES = {
    "vision": COMMON_PROBE,
    "sound": COMMON_PROBE
    + r"""
echo "@@ greeting"
docker logs voice-assistant 2>&1 | grep 'Startup greeting' | tail -n 2 | cut -c1-260
""",
    "main": COMMON_PROBE
    + r"""
echo "@@ hil lock: $(ls /tmp/hil.lock 2>/dev/null || echo none)"
""",
}


def command_post(expected: str) -> int:
    problems: list[str] = []
    for role in ("vision", "sound", "main"):
        code, out, err = ssh(role, "bash -s", timeout=60, stdin_text=PROBES[role])
        print(f"===== {role} (ssh rc={code})")
        print(out.rstrip())
        if err.strip():
            print("   stderr:", err.strip()[-400:])
        if code != 0:
            problems.append(f"{role}: ssh rc={code}")
            continue
        problems.extend(post_problems(role, out, expected))
    text, code = verdict(problems, "замечаний нет", "есть замечания")
    print(text)
    return code


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Проверки до и после выкатки на робота (только чтение)."
    )
    sub = parser.add_subparsers(dest="command", required=True)
    pre = sub.add_parser("pre", help="можно ли запускать «L: Deploy and Verify»")
    pre.add_argument(
        "pull_requests", nargs="*", type=int, help="PR, которые должны быть влиты"
    )
    pre.add_argument(
        "--lyrical-build",
        type=int,
        metavar="RUN_ID",
        help="сверить CI и пины ветки полной сборки RUN_ID (feature/lyrical — test-…, develop — dev-…)",
    )
    pre.add_argument(
        "--frozen",
        metavar="FULL_SHA",
        help="проверить закреплённую ветку испытания и её точный коммит после записи пинов",
    )
    pre.add_argument(
        "--switched",
        metavar="ФАЙЛ",
        action="append",
        default=[],
        help="файл платы, где после сборки намеренно повёрнут ключ (docker/sound/.env); можно назвать несколько",
    )
    post = sub.add_parser("post", help="как легла выкатка")
    post.add_argument(
        "commit", nargs="?", default="", help="коммит develop, который взяла выкатка"
    )
    arguments = parser.parse_args(argv)
    if arguments.command == "pre":
        if arguments.frozen is not None and arguments.lyrical_build is None:
            parser.error("--frozen требует --lyrical-build")
        if arguments.switched and arguments.frozen is None:
            parser.error("--switched требует --frozen: ключ поворачивают в ветке набора")
        return command_pre(
            arguments.pull_requests,
            arguments.lyrical_build,
            arguments.frozen,
            tuple(arguments.switched),
        )
    return command_post(arguments.commit)


if __name__ == "__main__":
    sys.exit(main())
