"""docker/build/scripts/cleanup_daemon_images.sh — копии образов сборок в демоне katana.

Сборка оставляет в демоне каждую `--load`-копию; 20.12.2026 они держали ~27 ГБ. Скрипт удаляет теги наших
репозиториев старше порога, если образ не нужен ни одному контейнеру и тег не из шаблонов площадки
(`quest-*`, `zenoh-router-*`). docker здесь подставной: состояние демона — JSON, вызовы пишутся в журнал.
"""

from __future__ import annotations

import json
import os
import re
import shutil
import stat
import subprocess
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[3] / "docker" / "build" / "scripts" / "cleanup_daemon_images.sh"
BASH = shutil.which("bash")

pytestmark = pytest.mark.skipif(BASH is None, reason="нужен bash")

NOW = 1_766_275_200  # 2025-12-21T00:00:00Z — «сейчас» для скрипта
HOUR = 3600

FAKE_DOCKER = r'''#!/usr/bin/env python3
import json, os, sys
state_path = os.environ["FAKE_DOCKER_STATE"]
state = json.load(open(state_path, encoding="utf-8"))
args = sys.argv[1:]
with open(os.environ["FAKE_DOCKER_LOG"], "a", encoding="utf-8") as log:
    log.write(" ".join(args) + "\n")
def save():
    json.dump(state, open(state_path, "w", encoding="utf-8"))
if args[:2] == ["ps", "-aq"]:
    if state.get("ps_fails"):
        sys.exit(1)
    print("\n".join(c["id"] for c in state["containers"]))
elif args[:1] == ["inspect"]:
    by_id = {c["id"]: c for c in state["containers"]}
    for cid in args[3:]:
        print(by_id[cid]["image"])
elif args[:2] == ["image", "ls"]:
    for image in state["images"]:
        print(image["repo"], image["tag"], image["id"])
elif args[:2] == ["image", "inspect"]:
    image = next(i for i in state["images"] if i["id"] == args[-1])
    print(image["last_tag_time"] + "|" + image["created"])
elif args[:1] == ["info"]:
    print(os.environ.get("FAKE_DOCKER_ROOT", "/nonexistent"))
elif args[:1] == ["rmi"]:
    repo, tag = args[1].rsplit(":", 1)
    image = next(i for i in state["images"] if i["repo"] == repo and i["tag"] == tag)
    others = [i for i in state["images"] if i["id"] == image["id"] and i is not image]
    if not others and any(c["image"] == image["id"] for c in state["containers"]):
        sys.exit(1)
    if image["tag"] in state.get("rmi_refuses", []):
        sys.exit(1)
    state["images"].remove(image)
    save()
else:
    sys.exit(f"неизвестный вызов: {args}")
'''


def _iso(age_hours: float) -> str:
    import datetime

    moment = datetime.datetime.fromtimestamp(NOW - age_hours * HOUR, datetime.timezone.utc)
    return moment.strftime("%Y-%m-%dT%H:%M:%S.123456789Z")


def _go_time(age_hours: float) -> str:
    """Как демон katana печатает LastTagTime: местное время, смещение и имя пояса (+0300 MSK)."""
    import datetime

    zone = datetime.timezone(datetime.timedelta(hours=3))
    moment = datetime.datetime.fromtimestamp(NOW - age_hours * HOUR, zone)
    return moment.strftime("%Y-%m-%d %H:%M:%S.123456789 +0300 MSK")


NEVER = "0001-01-01 00:00:00 +0000 UTC"


def _image(repo: str, tag: str, number: int, *, tagged_hours: float | None, created_hours: float = 500) -> dict:
    return {
        "repo": repo,
        "tag": tag,
        "id": "sha256:" + f"{number:064x}",
        "last_tag_time": _go_time(tagged_hours) if tagged_hours is not None else NEVER,
        "created": _iso(created_hours),
    }


LOCAL = "localhost:5000/krikz/rob_box"
GHCR = "ghcr.io/krikz/rob_box"
BASE = "localhost:5000/krikz/rob_box_base"


def _state() -> dict:
    images = [
        _image(LOCAL, "nav2-lyrical-test-a6310ba", 1, tagged_hours=72),  # старый — кандидат
        _image(GHCR, "oak-d-humble-dev", 2, tagged_hours=None, created_hours=600),  # LastTagTime нет → по Created
        _image(LOCAL, "lslidar-lyrical-test-8004d93", 3, tagged_hours=10, created_hours=900),  # свежий тег
        _image(LOCAL, "quest-lyrical-dev-1ccaffc-amd64", 4, tagged_hours=200),  # консоль площадки
        _image(LOCAL, "zenoh-router-1.10.2-pr2835-amd64", 5, tagged_hours=300),  # роутер площадки
        _image(LOCAL, "teleop-lyrical-test-f067df2", 6, tagged_hours=100),  # держит остановленный контейнер
        _image(BASE, "ros2-zenoh-lyrical-latest", 7, tagged_hours=60),  # база — кандидат
        _image("lscr.io/linuxserver/obsidian", "latest", 8, tagged_hours=5000),  # чужой
        _image(LOCAL, "<none>", 9, tagged_hours=None, created_hours=900),  # без тега — не наш случай
    ]
    containers = [
        {"id": "c" * 64, "image": images[5]["id"]},
        {"id": "d" * 64, "image": images[7]["id"]},
    ]
    return {"images": images, "containers": containers}


def _run(tmp_path: Path, state: dict, *args: str, env: dict | None = None) -> tuple[subprocess.CompletedProcess, list[str], dict]:
    bindir = tmp_path / "bin"
    bindir.mkdir(exist_ok=True)
    docker = bindir / "docker"
    docker.write_text(FAKE_DOCKER, encoding="utf-8")
    docker.chmod(docker.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)
    state_path = tmp_path / "state.json"
    state_path.write_text(json.dumps(state), encoding="utf-8")
    log = tmp_path / "docker.log"
    log.write_text("", encoding="utf-8")
    full_env = {
        **os.environ,
        "PATH": f"{bindir}{os.pathsep}{os.environ.get('PATH', '')}",
        "FAKE_DOCKER_STATE": str(state_path),
        "FAKE_DOCKER_LOG": str(log),
        "DAEMON_CLEANUP_NOW": str(NOW),
        **(env or {}),
    }
    result = subprocess.run(
        [BASH, str(SCRIPT), *args], capture_output=True, text=True, env=full_env, timeout=60, check=False
    )
    calls = log.read_text(encoding="utf-8").splitlines()
    return result, calls, json.loads(state_path.read_text(encoding="utf-8"))


def _rmi(calls: list[str]) -> list[str]:
    return [call.split(" ", 1)[1] for call in calls if call.startswith("rmi ")]


def test_dry_run_names_only_old_unused_images_of_our_repositories(tmp_path):
    result, calls, state = _run(tmp_path, _state())
    assert result.returncode == 0, result.stderr
    assert _rmi(calls) == []
    assert result.stdout.splitlines()[:3] == [
        f"удалил бы {LOCAL}:nav2-lyrical-test-a6310ba (72 ч)",
        f"удалил бы {GHCR}:oak-d-humble-dev (600 ч)",
        f"удалил бы {BASE}:ros2-zenoh-lyrical-latest (60 ч)",
    ]
    assert "итог: кандидатов 3; оставлены — контейнер 1, шаблон 2, моложе 48 ч 1, время не прочитано 0" in result.stdout
    assert "только показ: ничего не удалено" in result.stdout
    assert len(state["images"]) == 9


def test_apply_removes_exactly_the_candidates_by_tag(tmp_path):
    result, calls, state = _run(tmp_path, _state(), "--apply")
    assert result.returncode == 0, result.stderr
    assert _rmi(calls) == [
        f"{LOCAL}:nav2-lyrical-test-a6310ba",
        f"{GHCR}:oak-d-humble-dev",
        f"{BASE}:ros2-zenoh-lyrical-latest",
    ]
    left = {f"{i['repo']}:{i['tag']}" for i in state["images"]}
    assert f"{LOCAL}:quest-lyrical-dev-1ccaffc-amd64" in left
    assert f"{LOCAL}:zenoh-router-1.10.2-pr2835-amd64" in left
    assert f"{LOCAL}:teleop-lyrical-test-f067df2" in left
    assert f"{LOCAL}:lslidar-lyrical-test-8004d93" in left
    assert "lscr.io/linuxserver/obsidian:latest" in left
    summary = next(line for line in result.stdout.splitlines() if line.startswith("удалено 3, отказов 0; свободно на "))
    assert re.search(r"было \d+ ГБ, стало \d+ ГБ \(\+-?\d+\.\d ГБ\)$", summary), summary


def test_threshold_and_keep_patterns_come_from_arguments_and_environment(tmp_path):
    result, calls, _ = _run(
        tmp_path,
        _state(),
        "--min-age-hours",
        "100",
        env={"DAEMON_CLEANUP_KEEP": "oak-d-* quest-* zenoh-router-*"},
    )
    assert result.returncode == 0, result.stderr
    assert [line for line in result.stdout.splitlines() if line.startswith("удалил бы")] == []
    assert "кандидатов 0; оставлены — контейнер 1, шаблон 3, моложе 100 ч 3, время не прочитано 0" in result.stdout


def test_refused_rmi_is_reported_and_the_rest_goes_on(tmp_path):
    state = _state()
    state["rmi_refuses"] = ["oak-d-humble-dev"]
    result, calls, after = _run(tmp_path, state, "--apply")
    assert result.returncode == 0
    assert f"не удалён {GHCR}:oak-d-humble-dev — docker rmi отказал" in result.stdout
    assert "удалено 2, отказов 1; свободно на " in result.stdout
    assert f"{GHCR}:oak-d-humble-dev" in {f"{i['repo']}:{i['tag']}" for i in after["images"]}


def test_docker_failure_removes_nothing(tmp_path):
    state = _state()
    state["ps_fails"] = True
    result, calls, after = _run(tmp_path, state, "--apply")
    assert result.returncode == 1
    assert "ничего не удаляю" in result.stderr
    assert _rmi(calls) == [] and len(after["images"]) == 9


@pytest.mark.parametrize("args", [["--min-age-hours", "abc"], ["--min-age-hours"], ["--force"]])
def test_bad_arguments_are_refused(tmp_path, args):
    result, calls, _ = _run(tmp_path, _state(), *args)
    assert result.returncode == 2
    assert calls == []


def test_unreadable_tag_time_keeps_the_image_and_says_so(tmp_path):
    state = _state()
    state["images"][0]["last_tag_time"] = "вчера вечером"
    result, calls, _ = _run(tmp_path, state, "--apply")
    assert result.returncode == 0
    assert f"оставлен {LOCAL}:nav2-lyrical-test-a6310ba — время тега не прочитано" in result.stdout
    assert f"{LOCAL}:nav2-lyrical-test-a6310ba" not in _rmi(calls)
    assert "время не прочитано 1" in result.stdout
