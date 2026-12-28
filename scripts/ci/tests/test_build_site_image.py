"""Образ консоли `quest` под машину площадки: scripts/ci/build_site_image.py (#5573).

Реестр — настоящий http.server на 127.0.0.1 (как в test_verify_image_in_registry.py): скрипт ходит в него сам.
Git — настоящий, во временном каталоге: рабочее дерево на коммите образа робота создаёт и убирает сам скрипт.
Подставные — только сборка (`scripts/build/build.py` временного репозитория пишет свои аргументы в файл) и
проверка образа через docker.
"""

from __future__ import annotations

import importlib.util
import json
import os
import shutil
import subprocess
import threading
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPT = REPO_ROOT / "scripts" / "ci" / "build_site_image.py"
WORKFLOW = REPO_ROOT / ".github" / "workflows" / "L-Build Site Image.yml"
MANIFEST = REPO_ROOT / "docker" / "build-manifest.yaml"

spec = importlib.util.spec_from_file_location("build_site_image", SCRIPT)
site = importlib.util.module_from_spec(spec)
spec.loader.exec_module(site)

ROBOT_TAG = "dev-b8462e5"
SITE_TAG = "quest-lyrical-dev-b8462e5-amd64"
COMMIT = "b8462e5835de2b5c445d6bbcf2655559a7bc0863"
GOOD_SMOKE = "\n".join(
    [
        "arch x86_64",
        "caddy v2.11.9",
        "rmw_zenoh 0.10.9-1resolute.20261211.113911",
        *(f"import {module} OK" for module in site.SMOKE_MODULES),
        site.SMOKE_NODE_OK,
    ]
)
FINGERPRINT = "5b1f3c0d9a7e2b4c6d8e0f1a2b3c4d5e6f708192a3b4c5d6e7f8091a2b3c4d5e"
# Тег базы по хешу входов (#6657) — как его называет генератор коммита для linux/amd64.
INPUTS_TAG = "ros2-zenoh-lyrical-in-0123456789ab-amd64"
INPUTS_IMAGE = f"localhost:5000/krikz/rob_box_base:{INPUTS_TAG}"
FLOATING_TAGS = [
    "localhost:5000/krikz/rob_box_base:ros2-zenoh-lyrical-latest-amd64",
    "localhost:5000/krikz/rob_box_base:ros2-zenoh-lyrical-amd64",
]
GOOD_LABELS = {
    "maintainer": "rob_box_project",
    site.FINGERPRINT_LABEL: FINGERPRINT,
    site.DISTRO_LABEL: "lyrical",
}


# ── чистые функции ────────────────────────────────────────────────────────────────────────────


def test_commit_comes_from_the_robot_tag() -> None:
    assert site.commit_of("dev-b8462e5") == "b8462e5"
    assert site.commit_of("test-" + COMMIT) == COMMIT


@pytest.mark.parametrize(
    "tag",
    [
        "dev-b8462e5-amd64",
        "latest",
        "dev-",
        "dev-xyz1234",
        "b8462e5",
        "dev-b846",
        "DEV-b8462e5",
    ],
)
def test_tag_that_names_no_commit_is_refused(tag: str) -> None:
    with pytest.raises(site.SiteImageError, match="не вида"):
        site.commit_of(tag)


def test_site_tags_carry_the_platform_suffix() -> None:
    assert site.service_tag(ROBOT_TAG, "lyrical") == SITE_TAG
    assert site.base_tag("lyrical") == "ros2-zenoh-lyrical-amd64"
    assert (
        site.service_tag(ROBOT_TAG, "lyrical", "linux/arm64")
        == "quest-lyrical-dev-b8462e5-arm64"
    )


def test_guarded_tags_are_robot_tags_of_the_chain_only() -> None:
    tags = [
        "quest-lyrical-dev-b8462e5",
        "quest-lyrical-dev-b8462e5-amd64",
        "quest-buildcache",
        "quest-buildcache-amd64",
        "msgs-lyrical-c02fab08de47",
        "msgs-lyrical-8ad398c04732-amd64",
        "nav2-lyrical-dev-364371a",
        "zenoh-router-1.10.2-pr2835",
    ]
    assert site.guarded_tags(site.REPOSITORY, tags) == [
        "msgs-lyrical-c02fab08de47",
        "quest-buildcache",
        "quest-lyrical-dev-b8462e5",
    ]
    base = [
        "ros2-zenoh-lyrical",
        "ros2-zenoh-lyrical-amd64",
        "ros2-zenoh-buildcache",
        "pcl-lyrical-latest",
    ]
    assert site.guarded_tags(site.BASE_REPOSITORY, base) == [
        "ros2-zenoh-buildcache",
        "ros2-zenoh-lyrical",
    ]
    assert site.guarded_tags("krikz/other", tags) == []


def test_changed_tags_names_a_moved_and_a_vanished_tag() -> None:
    before = {"r:a": "sha256:1", "r:b": "sha256:2", "r:c": "sha256:3"}
    after = {"r:a": "sha256:1", "r:b": "sha256:9", "r:d": "sha256:4"}
    assert site.changed_tags(before, after) == [
        "r:b: было sha256:2, стало sha256:9",
        "r:c: было sha256:3, стало нет",
    ]
    assert site.changed_tags(before, dict(before, extra="sha256:5")) == []


def test_base_report_tells_a_cache_hit_from_a_rebuild() -> None:
    image = "`krikz/rob_box_base:ros2-zenoh-lyrical-amd64`"
    name = site.base_tag("lyrical")
    built = site.BaseOutcome("built")
    assert site.base_report(name, "sha256:1", "sha256:1", built) == (
        f"База {image}: не изменилась (сборка по кешу), `sha256:1`"
    )
    assert site.base_report(name, "sha256:1", "sha256:2", built) == (
        f"База {image}: пересобрана — было `sha256:1`, стало `sha256:2`"
    )
    assert site.base_report(name, None, "sha256:2", built) == (
        f"База {image}: собрана этим запуском, `sha256:2`"
    )
    assert site.base_report(name, "sha256:1", "sha256:1", site.BaseOutcome("kept")) == (
        f"База {image}: не собиралась, в реестре `sha256:1`"
    )


def test_base_report_names_the_image_of_the_inputs() -> None:
    """#6657: база с теми же входами не собирается — строка говорит, на какой образ смотрят плавающие теги."""
    image = "`krikz/rob_box_base:ros2-zenoh-lyrical-amd64`"
    name = site.base_tag("lyrical")
    inputs = site.BaseOutcome("inputs", INPUTS_TAG)
    assert site.base_report(name, "sha256:1", "sha256:1", inputs) == (
        f"База {image}: не собиралась — образ её входов `{INPUTS_TAG}` уже в реестре, `sha256:1`"
    )
    assert site.base_report(name, "sha256:2", "sha256:1", inputs) == (
        f"База {image}: не собиралась — переведена на образ её входов `{INPUTS_TAG}`: "
        "было `sha256:2`, стало `sha256:1`"
    )
    assert site.base_report(name, "sha256:1", "sha256:2", site.BaseOutcome("built", INPUTS_TAG)) == (
        f"База {image}: пересобрана — было `sha256:1`, стало `sha256:2`; тег входов `{INPUTS_TAG}`"
    )


@pytest.mark.parametrize(
    ("keep_base", "rebuild_base", "base_in_registry", "mode"),
    [
        (False, False, True, "inputs"),
        (False, False, False, "inputs"),
        (False, True, True, "build"),
        (True, False, True, "keep"),
        # Без базы службу не собрать: --keep-base без тега базы в реестре — как обычный запуск.
        (True, False, False, "inputs"),
    ],
)
def test_base_mode(keep_base: bool, rebuild_base: bool, base_in_registry: bool, mode: str) -> None:
    assert site.base_mode(keep_base, rebuild_base, base_in_registry) == mode


def test_image_reference_is_split_into_repository_and_tag() -> None:
    assert site.split_image(INPUTS_IMAGE) == ("krikz/rob_box_base", INPUTS_TAG)


def test_rmw_version_is_read_from_the_smoke_output() -> None:
    assert site.rmw_version(GOOD_SMOKE) == "0.10.9-1resolute.20261211.113911"
    # Пакета нет или dpkg-query промолчал: строка без версии — не версия.
    assert (
        site.rmw_version(
            GOOD_SMOKE.replace(
                "rmw_zenoh 0.10.9-1resolute.20261211.113911", "rmw_zenoh "
            )
        )
        == ""
    )
    assert site.rmw_version("arch x86_64") == ""
    # Версия — справка, не условие годности: образ без неё проверку проходит.
    silent = "\n".join(
        line for line in GOOD_SMOKE.splitlines() if not line.startswith("rmw_zenoh")
    )
    assert site.smoke_failures(silent) == []


def test_smoke_script_names_the_rmw_zenoh_package_of_the_image_distribution() -> None:
    assert (
        "dpkg-query -W -f='${Version}' \"ros-${ROS_DISTRO:-lyrical}-rmw-zenoh-cpp\""
        in site.SMOKE_SCRIPT
    )


def test_smoke_output_is_judged_line_by_line() -> None:
    assert site.smoke_failures(GOOD_SMOKE) == []
    assert site.smoke_failures(GOOD_SMOKE.replace("arch x86_64", "arch aarch64")) != []
    assert site.smoke_failures(GOOD_SMOKE.replace("caddy v2.11.9", "caddy ")) == [
        "Caddy не назвал версию"
    ]
    broken = GOOD_SMOKE.replace(
        "import rob_box_quest.quest_node OK",
        "import rob_box_quest.quest_node FAIL ModuleNotFoundError",
    )
    assert site.smoke_failures(broken) == ["не импортируется rob_box_quest.quest_node"]
    assert len(site.smoke_failures("")) == 3 + len(site.SMOKE_MODULES)


def test_fingerprint_label_is_required_and_names_the_distribution() -> None:
    """#6302: по метке шаг выкатки узнаёт консоль; без неё или с пустой меткой образ тем же не считается."""
    assert site.fingerprint_failures(GOOD_LABELS, "lyrical") == []
    broken_labels = (
        {},
        None,
        {**GOOD_LABELS, site.FINGERPRINT_LABEL: ""},
        {**GOOD_LABELS, site.FINGERPRINT_LABEL: "abc"},
    )
    for broken in broken_labels:
        failures = site.fingerprint_failures(broken, "lyrical")
        assert failures and site.FINGERPRINT_LABEL in failures[0] and "--rebuild" in failures[0], broken
    assert site.fingerprint_failures({**GOOD_LABELS, site.DISTRO_LABEL: "humble"}, "lyrical") == [
        f"метка {site.DISTRO_LABEL}: 'humble', а сборка под 'lyrical'"
    ]


def test_labels_are_the_ones_the_dockerfile_sets() -> None:
    """Имена меток — те, что ставят последние строки Dockerfile консоли (полноту отпечатка сверяет
    tests/unit/docker/test_quest_fingerprint.py)."""
    dockerfile = (REPO_ROOT / "docker" / "site" / "quest" / "Dockerfile").read_text(encoding="utf-8")
    assert f'{site.FINGERPRINT_LABEL}="${{SOURCE_HASH}}"' in dockerfile
    assert f'{site.DISTRO_LABEL}="${{ROS_DISTRO}}"' in dockerfile


def test_image_whose_node_does_not_construct_is_named_with_the_reason() -> None:
    # Сбой 13.12.2026 (#5665): модуль импортируется, конструктор падает. Импорты в выводе все на месте.
    reported = "node QuestNode FAIL exit=1 AttributeError: 'QuestNode' object has no attribute 'bridge'"
    assert site.smoke_failures(GOOD_SMOKE.replace(site.SMOKE_NODE_OK, reported)) == [
        f"узел QuestNode не создаётся: {reported}"
    ]
    silent = "\n".join(
        line for line in GOOD_SMOKE.splitlines() if line != site.SMOKE_NODE_OK
    )
    assert site.smoke_failures(silent) == ["узел QuestNode не создаётся"]


def test_command_is_logged_on_one_line() -> None:
    command = ["docker", "run", "--rm", "image", "-c", site.SMOKE_SCRIPT]
    line = site.shown(command)
    assert "\n" not in line
    assert line.startswith("docker run --rm image -c <сценарий, строк: ")
    assert site.shown(["git", "worktree", "list"]) == "git worktree list"


def test_smoke_script_imports_every_module_it_judges() -> None:
    assert "for module in " + " ".join(site.SMOKE_MODULES) + "; do" in site.SMOKE_SCRIPT
    assert "MODULES" not in site.SMOKE_SCRIPT


def test_smoke_script_constructs_the_node_under_a_time_limit() -> None:
    assert (
        "QuestNode()" in site.SMOKE_NODE_SNIPPET
        and "rclpy.init()" in site.SMOKE_NODE_SNIPPET
    )
    assert (
        f'timeout {site.SMOKE_NODE_TIMEOUT_S} python3 -c "{site.SMOKE_NODE_SNIPPET}"'
        in site.SMOKE_SCRIPT
    )
    assert f'echo "{site.SMOKE_NODE_OK}"' in site.SMOKE_SCRIPT
    for placeholder in ("NODE_SNIPPET", "NODE_TIMEOUT", "NODE_OK"):
        assert placeholder not in site.SMOKE_SCRIPT
    # Сценарий идёт в bash -c в двойных кавычках: в самой вставке их быть не должно.
    assert '"' not in site.SMOKE_NODE_SNIPPET and "$" not in site.SMOKE_NODE_SNIPPET


def test_smoke_container_has_no_network(monkeypatch: pytest.MonkeyPatch) -> None:
    commands: list[list[str]] = []

    def fake_run(command, cwd=None, capture=False):
        commands.append(command)
        return GOOD_SMOKE

    monkeypatch.setattr(site, "run", fake_run)
    assert (
        site.smoke("registry:5000/krikz/rob_box:quest-lyrical-dev-b8462e5-amd64")
        == GOOD_SMOKE
    )
    docker_run = next(
        command for command in commands if command[:2] == ["docker", "run"]
    )
    network = docker_run.index("--network")
    assert docker_run[network + 1] == "none"
    assert network < docker_run.index(
        "registry:5000/krikz/rob_box:quest-lyrical-dev-b8462e5-amd64"
    )


LOCAL_IMAGES = "\n".join(
    [
        "ghcr.io/krikz/rob_box:quest-lyrical-dev-0000001-amd64\tsha256:a1\t2026-12-19 06:33:00 +0300 MSK",
        "ghcr.io/krikz/rob_box:quest-lyrical-dev-0000002-amd64\tsha256:a2\t2026-12-19 06:33:00 +0300 MSK",
        "ghcr.io/krikz/rob_box:quest-lyrical-dev-0000003-amd64\tsha256:a3\t2026-12-19 06:33:00 +0300 MSK",
        "ghcr.io/krikz/rob_box:quest-lyrical-dev-0000004-amd64\tsha256:a4\t2026-12-24 06:33:00 +0300 MSK",
    ]
)


def test_only_old_console_images_without_a_container_leave_the_disk() -> None:
    """Старый без контейнера — мусор; из второго создан контейнер по имени, из третьего — по ID; четвёртый свежий."""
    used = {"ghcr.io/krikz/rob_box:quest-lyrical-dev-0000002-amd64", "sha256:a3"}
    now = datetime(2026, 12, 27, tzinfo=timezone.utc)
    assert site.stale_images(LOCAL_IMAGES, used, now) == ["ghcr.io/krikz/rob_box:quest-lyrical-dev-0000001-amd64"]
    assert site.stale_images("", used, now) == []


@pytest.mark.parametrize("docker_works", [True, False])
def test_cleanup_removes_the_stale_and_never_fails_the_build(
    monkeypatch: pytest.MonkeyPatch, capsys, docker_works: bool
) -> None:
    commands: list[list[str]] = []

    def fake_run(command, cwd=None, capture=False):
        commands.append(command)
        if command[:3] == ["docker", "image", "ls"]:
            return LOCAL_IMAGES.replace("2026-", "2025-")
        if command[1] == "ps":
            return "c1\n"
        if command[1] == "inspect":
            return "sha256:a3 ghcr.io/krikz/rob_box:quest-lyrical-dev-0000002-amd64\n"
        if not docker_works:
            raise site.SiteImageError("демон не ответил")
        return ""

    monkeypatch.setattr(site, "run", fake_run)
    site.drop_stale_images()
    prefix = "ghcr.io/krikz/rob_box:quest-lyrical-dev-000000"
    assert commands[-1] == ["docker", "image", "rm", f"{prefix}1-amd64", f"{prefix}4-amd64"]
    assert ("::warning::" in capsys.readouterr().out) is not docker_works


NODE_STDERR_OF_THE_INCIDENT = """[WARN] [1797161014.1] [rmw_zenoh_cpp]: Unable to connect to a Zenoh router.
[WARN] [1797161015.2] [quest_node]: Quest PIN: 000000 (show this to operator)
Traceback (most recent call last):
  File "<string>", line 1, in <module>
  File "/ws/install/rob_box_quest/lib/python3.10/site-packages/rob_box_quest/quest_node.py", line 2051, in __init__
AttributeError: 'QuestNode' object has no attribute 'bridge'
2026-12-13T10:20:50.660713Z  INFO ThreadId(01) zenoh::api::session: close session zid=f85f
"""
NODE_STDERR_WITHOUT_A_PYTHON_ERROR = """[WARN] [1797161015.2] [quest_node]: Quest PIN: 000000 (show this to operator)
[INFO] [1797161016.3] [quest_node]: последняя строка журнала узла
"""


def _run_smoke_script(tmp_path: Path, node_exit: int, node_stderr: str) -> list[str]:
    """Сценарий проверки под настоящим bash; подставные — только `python3` и `caddy` образа."""
    stubs = tmp_path / "bin"
    stubs.mkdir()
    (tmp_path / "node_stderr.txt").write_text(node_stderr, encoding="utf-8")
    python_stub = stubs / "python3"
    python_stub.write_text(
        "#!/bin/bash\n"
        'case "$2" in\n'
        f'  *QuestNode*) cat "{tmp_path / "node_stderr.txt"}" >&2; exit {node_exit} ;;\n'
        "  *) exit 0 ;;\n"
        "esac\n",
        encoding="utf-8",
    )
    caddy_stub = stubs / "caddy"
    caddy_stub.write_text("#!/bin/bash\necho 'v2.11.9 h1:stub'\n", encoding="utf-8")
    for stub in (python_stub, caddy_stub):
        stub.chmod(0o755)
    environment = dict(os.environ, PATH=f"{stubs}{os.pathsep}{os.environ['PATH']}")
    result = subprocess.run(
        ["bash", "-c", site.SMOKE_SCRIPT],
        capture_output=True,
        text=True,
        env=environment,
        timeout=60,
        check=False,
    )
    return [line for line in result.stdout.splitlines() if line.strip()]


needs_bash = pytest.mark.skipif(
    os.name == "nt" or shutil.which("bash") is None,
    reason="сценарий проверки образа — bash, как в образе",
)


@needs_bash
def test_smoke_script_reports_a_node_that_constructs(tmp_path: Path) -> None:
    lines = _run_smoke_script(
        tmp_path, node_exit=0, node_stderr=NODE_STDERR_WITHOUT_A_PYTHON_ERROR
    )
    assert site.SMOKE_NODE_OK in lines
    assert [line for line in lines if line.startswith("import ")] == [
        f"import {module} OK" for module in site.SMOKE_MODULES
    ]
    assert "caddy v2.11.9" in lines


@needs_bash
def test_smoke_script_names_the_python_error_and_never_prints_the_pin(
    tmp_path: Path,
) -> None:
    lines = _run_smoke_script(
        tmp_path, node_exit=1, node_stderr=NODE_STDERR_OF_THE_INCIDENT
    )
    assert (
        "node QuestNode FAIL exit=1 AttributeError: 'QuestNode' object has no attribute 'bridge'"
        in lines
    )
    assert site.SMOKE_NODE_OK not in lines
    assert not any("PIN" in line for line in lines)
    machine = subprocess.run(
        ["uname", "-m"], capture_output=True, text=True, check=True
    ).stdout.strip()
    platform = {"x86_64": "linux/amd64", "aarch64": "linux/arm64"}.get(
        machine, site.PLATFORM
    )
    assert site.smoke_failures("\n".join(lines), platform) == [
        "узел QuestNode не создаётся: node QuestNode FAIL exit=1 "
        "AttributeError: 'QuestNode' object has no attribute 'bridge'"
    ]


@needs_bash
def test_smoke_script_falls_back_to_the_last_line_when_there_is_no_python_error(
    tmp_path: Path,
) -> None:
    lines = _run_smoke_script(
        tmp_path, node_exit=124, node_stderr=NODE_STDERR_WITHOUT_A_PYTHON_ERROR
    )
    assert (
        "node QuestNode FAIL exit=124 [INFO] [1797161016.3] [quest_node]: последняя строка журнала узла"
        in lines
    )
    assert not any("PIN" in line for line in lines)


# ── согласие с манифестом и файлом пинов ──────────────────────────────────────────────────────


def test_constants_match_the_build_manifest() -> None:
    manifest = yaml.safe_load(MANIFEST.read_text(encoding="utf-8"))
    quest = manifest["pis"]["sound"]["services"][site.SERVICE]
    assert quest["base"]["family"] == site.BASE_FAMILY
    # Пина в .image-versions.* у образа площадки нет (site_only, #5848): тег по умолчанию — последний коммит ветки.
    assert quest["site_only"] is True
    assert quest.get("image_versions", False) is False
    assert (
        quest["msgs_image"] is True
    ), "образ сообщений входит в цепочку: его теги тоже под охраной"
    assert (
        manifest["defaults"]["platform"] != site.PLATFORM
    ), "платформа площадки — не платформа робота"
    assert site.BASE_FAMILY in manifest["base_images"]["images"]


# ── реестр на 127.0.0.1 ───────────────────────────────────────────────────────────────────────


class Registry:
    """Реестр с состоянием: {репозиторий: {тег: дайджест}}."""

    def __init__(self) -> None:
        self.tags: dict[str, dict[str, str]] = {
            site.REPOSITORY: {},
            site.BASE_REPOSITORY: {},
        }
        registry = self

        class Handler(BaseHTTPRequestHandler):
            def _manifest(self) -> str | None:
                for repository, tags in registry.tags.items():
                    prefix = f"/v2/{repository}/manifests/"
                    if self.path.startswith(prefix):
                        return tags.get(self.path[len(prefix) :])
                return None

            def do_HEAD(self) -> None:  # noqa: N802 (имя задано BaseHTTPRequestHandler)
                digest = self._manifest()
                if digest is None:
                    self.send_response(404)
                    self.end_headers()
                    return
                self.send_response(200)
                self.send_header("Docker-Content-Digest", digest)
                self.send_header("Content-Length", "0")
                self.end_headers()

            def do_GET(self) -> None:  # noqa: N802
                for repository, tags in registry.tags.items():
                    if self.path == f"/v2/{repository}/tags/list":
                        body = json.dumps(
                            {"name": repository, "tags": sorted(tags) or None}
                        ).encode("utf-8")
                        self.send_response(200)
                        self.send_header("Content-Type", "application/json")
                        self.send_header("Content-Length", str(len(body)))
                        self.end_headers()
                        self.wfile.write(body)
                        return
                self.send_error(404, "name unknown")

            def log_message(self, *_args) -> None:  # тишина в выводе pytest
                return

        self.server = HTTPServer(("127.0.0.1", 0), Handler)
        self.address = f"127.0.0.1:{self.server.server_address[1]}"
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def close(self) -> None:
        self.server.shutdown()
        self.server.server_close()


@pytest.fixture()
def registry():
    instance = Registry()
    instance.tags[site.REPOSITORY].update(
        {
            "quest-lyrical-dev-b8462e5": "sha256:robot-quest",
            "quest-buildcache": "sha256:robot-cache",
            "msgs-lyrical-c02fab08de47": "sha256:robot-msgs",
            "nav2-lyrical-dev-364371a": "sha256:nav2",
        }
    )
    instance.tags[site.BASE_REPOSITORY].update(
        {
            "ros2-zenoh-lyrical": "sha256:robot-base",
            "ros2-zenoh-lyrical-amd64": "sha256:site-base",
        }
    )
    yield instance
    instance.close()


def test_registry_reads(registry: Registry) -> None:
    assert (
        site.registry_digest(registry.address, site.REPOSITORY, "quest-buildcache")
        == "sha256:robot-cache"
    )
    assert site.registry_digest(registry.address, site.REPOSITORY, SITE_TAG) is None
    assert site.registry_tags(registry.address, "krikz/unknown") == []
    assert site.robot_digests(registry.address) == {
        "krikz/rob_box:msgs-lyrical-c02fab08de47": "sha256:robot-msgs",
        "krikz/rob_box:quest-buildcache": "sha256:robot-cache",
        "krikz/rob_box:quest-lyrical-dev-b8462e5": "sha256:robot-quest",
        "krikz/rob_box_base:ros2-zenoh-lyrical": "sha256:robot-base",
    }


def test_registry_that_does_not_answer_is_an_error_not_an_empty_list() -> None:
    with pytest.raises(site.SiteImageError, match="не отвечает"):
        site.registry_tags("127.0.0.1:1", site.REPOSITORY)
    with pytest.raises(site.SiteImageError, match="не отвечает"):
        site.registry_digest("127.0.0.1:1", site.REPOSITORY, SITE_TAG)


# ── порядок работы: сборка и проверка образа подставные ───────────────────────────────────────


@pytest.fixture()
def flow(registry: Registry, monkeypatch: pytest.MonkeyPatch, tmp_path: Path):
    """main() на реестре-сервере. Сборка кладёт тег площадки в реестр; что ещё она делает, задаёт тест."""
    calls: dict[str, list] = {"build": [], "smoke": [], "labels": [], "cleanup": []}
    # base — дайджест базы после сборки: тот же, что в реестре (сборка по кешу), пока тест не задал другой.
    # base_action — что сделала с базой сборка, если трогала её: собрала или нашла образ тех же входов (#6657).
    behaviour = {
        "push": True,
        "also": lambda: None,
        "smoke": GOOD_SMOKE,
        "base": "sha256:site-base",
        "base_action": "built",
        "labels": GOOD_LABELS,
    }

    def fake_build(repo_root, commit, tag, registry_address, ros_distro, mode):
        calls["build"].append(
            {
                "commit": commit,
                "tag": tag,
                "mode": mode,
                "ros_distro": ros_distro,
            }
        )
        outcome = site.BaseOutcome("kept")
        if mode != site.BASE_KEEP:
            registry.tags[site.BASE_REPOSITORY][site.base_tag(ros_distro)] = behaviour[
                "base"
            ]
            outcome = site.BaseOutcome(behaviour["base_action"], INPUTS_TAG)
        if behaviour["push"]:
            registry.tags[site.REPOSITORY][
                site.service_tag(tag, ros_distro)
            ] = "sha256:site-quest"
        behaviour["also"]()
        return outcome

    def fake_smoke(image):
        calls["smoke"].append(image)
        return behaviour["smoke"]

    def fake_labels(image):
        calls["labels"].append(image)
        return behaviour["labels"]

    monkeypatch.setattr(site, "build", fake_build)
    monkeypatch.setattr(site, "smoke", fake_smoke)
    monkeypatch.setattr(site, "image_labels", fake_labels)
    monkeypatch.setattr(site, "drop_stale_images", lambda: calls["cleanup"].append(True))
    # Коммит по тегу ищет настоящий git — это проверяют тесты ниже; здесь любой тег ведёт к COMMIT.
    monkeypatch.setattr(site, "resolve_commit", lambda _root, _short: COMMIT)
    summary = tmp_path / "summary.md"

    def run(*arguments: str) -> int:
        return site.main(
            ["--registry", registry.address, "--summary", str(summary), *arguments]
        )

    return run, calls, behaviour, summary


def test_missing_site_tag_is_built_checked_and_reported(
    flow, registry: Registry, capsys
) -> None:
    run, calls, _behaviour, summary = flow
    assert run("--tag", ROBOT_TAG) == 0
    assert calls["build"] == [
        {
            "commit": COMMIT,
            "tag": ROBOT_TAG,
            "mode": "inputs",
            "ros_distro": "lyrical",
        }
    ]
    assert calls["smoke"] == [f"{registry.address}/krikz/rob_box:{SITE_TAG}"]
    text = summary.read_text(encoding="utf-8")
    assert f"`krikz/rob_box:{SITE_TAG}`" in text
    assert "`sha256:site-quest`" in text
    assert "Собран этим запуском" in text
    assert (
        "- База `krikz/rob_box_base:ros2-zenoh-lyrical-amd64`: не изменилась (сборка по кешу), `sha256:site-base`; "
        f"тег входов `{INPUTS_TAG}`"
        in text
    )
    assert (
        "- rmw_zenoh образа: `0.10.9-1resolute.20261211.113911` — у плат робота должна быть та же версия"
        in text
    )
    assert "QUEST_TAG=dev-b8462e5-amd64\nQUEST_PLATFORM=linux/amd64" in text
    assert "Теги робота до и после: 4, изменений нет" in text
    assert f"- Отпечаток входов (`rob-box.source-hash`): `{FINGERPRINT}`" in text
    assert calls["labels"] == calls["smoke"]
    assert calls["cleanup"] == [True]
    assert "::error::" not in capsys.readouterr().out


def test_base_changed_in_the_commit_is_rebuilt_and_both_digests_are_reported(
    flow, registry: Registry, capsys
) -> None:
    """19.12.2026: тег базы был в реестре, и образ консоли дважды молча собрался на старой базе (#6378, #6392)."""
    run, calls, behaviour, summary = flow
    behaviour["base"] = "sha256:site-base-of-this-commit"
    assert run("--tag", ROBOT_TAG) == 0
    assert calls["build"][0]["mode"] == "inputs"
    line = (
        "База `krikz/rob_box_base:ros2-zenoh-lyrical-amd64`: пересобрана — "
        "было `sha256:site-base`, стало `sha256:site-base-of-this-commit`"
    )
    assert "- " + line in summary.read_text(encoding="utf-8")
    assert line in capsys.readouterr().out


def test_first_base_of_a_distribution_is_reported_as_built(
    flow, registry: Registry
) -> None:
    run, calls, _behaviour, summary = flow
    del registry.tags[site.BASE_REPOSITORY]["ros2-zenoh-lyrical-amd64"]
    assert run("--tag", ROBOT_TAG) == 0
    assert calls["build"][0]["mode"] == "inputs"
    assert (
        "База `krikz/rob_box_base:ros2-zenoh-lyrical-amd64`: собрана этим запуском, `sha256:site-base`"
        in summary.read_text(encoding="utf-8")
    )


def test_keep_base_leaves_the_base_of_the_registry_and_says_so(
    flow, registry: Registry
) -> None:
    run, calls, behaviour, summary = flow
    behaviour["base"] = "sha256:must-not-appear"
    assert run("--tag", ROBOT_TAG, "--keep-base") == 0
    assert calls["build"][0]["mode"] == "keep"
    assert (
        registry.tags[site.BASE_REPOSITORY]["ros2-zenoh-lyrical-amd64"]
        == "sha256:site-base"
    )
    assert (
        "База `krikz/rob_box_base:ros2-zenoh-lyrical-amd64`: не собиралась, в реестре `sha256:site-base`"
        in summary.read_text(encoding="utf-8")
    )


def test_keep_base_still_builds_a_base_that_is_not_in_the_registry(
    flow, registry: Registry
) -> None:
    run, calls, _behaviour, _summary = flow
    del registry.tags[site.BASE_REPOSITORY]["ros2-zenoh-lyrical-amd64"]
    assert run("--tag", ROBOT_TAG, "--keep-base") == 0
    assert calls["build"][0]["mode"] == "inputs", "без базы службу не собрать"


def test_base_of_the_same_inputs_is_not_built_and_the_summary_names_its_image(
    flow, registry: Registry
) -> None:
    """#6657: образ входов базы уже в реестре — база не собирается, итог называет тег входов."""
    run, calls, behaviour, summary = flow
    behaviour["base_action"] = "inputs"
    assert run("--tag", ROBOT_TAG) == 0
    assert calls["build"][0]["mode"] == "inputs"
    assert (
        "- База `krikz/rob_box_base:ros2-zenoh-lyrical-amd64`: не собиралась — образ её входов "
        f"`{INPUTS_TAG}` уже в реестре, `sha256:site-base`"
        in summary.read_text(encoding="utf-8")
    )


def test_rebuild_base_flag_builds_the_base_over_the_image_of_its_inputs(flow) -> None:
    run, calls, _behaviour, _summary = flow
    assert run("--tag", ROBOT_TAG, "--rebuild-base") == 0
    assert calls["build"][0]["mode"] == "build"


def test_keep_base_and_rebuild_base_together_are_refused(flow, capsys) -> None:
    run, calls, _behaviour, _summary = flow
    with pytest.raises(SystemExit) as refused:
        run("--tag", ROBOT_TAG, "--keep-base", "--rebuild-base")
    assert refused.value.code == 2
    assert calls["build"] == []
    assert "--rebuild-base" in capsys.readouterr().err


def test_image_that_does_not_name_its_rmw_zenoh_is_reported_for_a_manual_check(
    flow,
) -> None:
    run, _calls, behaviour, summary = flow
    behaviour["smoke"] = "\n".join(
        line for line in GOOD_SMOKE.splitlines() if not line.startswith("rmw_zenoh")
    )
    assert run("--tag", ROBOT_TAG) == 0
    assert (
        "- rmw_zenoh образа: версия не определена — сверьте с платами робота вручную"
        in summary.read_text(encoding="utf-8")
    )


def test_tag_already_in_the_registry_is_not_rebuilt_but_is_checked(
    flow, registry: Registry
) -> None:
    run, calls, _behaviour, summary = flow
    registry.tags[site.REPOSITORY][SITE_TAG] = "sha256:earlier"
    assert run("--tag", ROBOT_TAG) == 0
    assert calls["build"] == []
    assert len(calls["smoke"]) == 1
    text = summary.read_text(encoding="utf-8")
    assert "`sha256:earlier`" in text
    assert "Уже лежал в реестре, сборки не было" in text
    assert (
        "База `krikz/rob_box_base:ros2-zenoh-lyrical-amd64`: не собиралась, в реестре `sha256:site-base`"
        in text
    )


def test_rebuild_flag_builds_over_an_existing_tag(flow, registry: Registry) -> None:
    run, calls, _behaviour, summary = flow
    registry.tags[site.REPOSITORY][SITE_TAG] = "sha256:earlier"
    assert run("--tag", ROBOT_TAG, "--rebuild") == 0
    assert len(calls["build"]) == 1
    assert "`sha256:site-quest`" in summary.read_text(encoding="utf-8")


def test_without_a_tag_the_head_of_the_branch_is_built(
    flow, monkeypatch: pytest.MonkeyPatch
) -> None:
    run, calls, _behaviour, _summary = flow
    roots: list[Path] = []

    def fake_head_tag(repo_root: Path) -> str:
        roots.append(repo_root)
        return ROBOT_TAG

    monkeypatch.setattr(site, "head_tag", fake_head_tag)
    assert run() == 0
    assert roots == [REPO_ROOT]
    assert [call["tag"] for call in calls["build"]] == [ROBOT_TAG]


@pytest.mark.parametrize(
    ("robot_tag", "new_digest"),
    [
        ("quest-lyrical-dev-b8462e5", "sha256:overwritten"),
        ("quest-buildcache", "sha256:cache-moved"),
    ],
)
def test_build_that_moves_a_robot_tag_is_refused(
    flow, registry: Registry, capsys, robot_tag: str, new_digest: str
) -> None:
    run, calls, behaviour, summary = flow
    behaviour["also"] = lambda: registry.tags[site.REPOSITORY].__setitem__(
        robot_tag, new_digest
    )
    assert run("--tag", ROBOT_TAG) == 1
    output = capsys.readouterr().out
    assert "::error::теги робота изменились" in output
    assert f"krikz/rob_box:{robot_tag}: было" in output and new_digest in output
    assert (
        calls["smoke"] == []
    ), "образ не проверяется и не объявляется, раз сборка задела робота"
    assert not summary.exists()


def test_build_that_moves_the_robot_base_is_refused(
    flow, registry: Registry, capsys
) -> None:
    run, _calls, behaviour, _summary = flow
    base_tags = registry.tags[site.BASE_REPOSITORY]
    behaviour["also"] = lambda: base_tags.__setitem__(
        "ros2-zenoh-lyrical", "sha256:amd64-over-arm64"
    )
    assert run("--tag", ROBOT_TAG) == 1
    assert (
        "krikz/rob_box_base:ros2-zenoh-lyrical: было sha256:robot-base"
        in capsys.readouterr().out
    )


def test_new_robot_tag_from_a_parallel_robot_build_is_not_an_error(
    flow, registry: Registry
) -> None:
    run, _calls, behaviour, _summary = flow
    robot_tags = registry.tags[site.REPOSITORY]
    behaviour["also"] = lambda: robot_tags.__setitem__(
        "quest-lyrical-dev-f999041", "sha256:new-robot"
    )
    assert run("--tag", ROBOT_TAG) == 0


def test_build_that_leaves_no_site_tag_is_refused(flow, capsys) -> None:
    run, _calls, behaviour, summary = flow
    behaviour["push"] = False
    assert run("--tag", ROBOT_TAG) == 1
    assert (
        f"после сборки тега krikz/rob_box:{SITE_TAG} в реестре нет"
        in capsys.readouterr().out
    )
    assert not summary.exists()


def test_image_that_fails_the_check_is_refused(flow, capsys) -> None:
    run, _calls, behaviour, summary = flow
    behaviour["smoke"] = GOOD_SMOKE.replace("arch x86_64", "arch aarch64")
    assert run("--tag", ROBOT_TAG) == 1
    assert "::error::образ не прошёл проверку" in capsys.readouterr().out
    assert not summary.exists()


def test_image_without_the_fingerprint_label_is_refused(flow, registry: Registry, capsys) -> None:
    """#6302: образ из реестра старше метки (или Dockerfile её потерял) — отказ с подсказкой пересобрать."""
    run, calls, behaviour, summary = flow
    registry.tags[site.REPOSITORY][SITE_TAG] = "sha256:before-the-label"
    behaviour["labels"] = {"maintainer": "rob_box_project"}
    assert run("--tag", ROBOT_TAG) == 1
    assert calls["build"] == []
    out = capsys.readouterr().out
    assert f"::error::образ не прошёл проверку: нет отпечатка входов в метке {site.FINGERPRINT_LABEL}" in out
    assert "--rebuild" in out
    assert not summary.exists()


@pytest.mark.parametrize("tag", ["dev-b8462e5-amd64", "latest"])
def test_wrong_tag_is_refused_before_the_registry_is_touched(
    flow, capsys, tag: str
) -> None:
    run, calls, _behaviour, _summary = flow
    assert run("--tag", tag) == 1
    assert not any(calls.values())
    assert "::error::тег" in capsys.readouterr().out


def test_registry_down_is_refused_before_the_build(
    monkeypatch: pytest.MonkeyPatch, capsys
) -> None:
    built = []
    monkeypatch.setattr(site, "build", lambda *arguments: built.append(arguments))
    monkeypatch.setattr(site, "resolve_commit", lambda _root, _short: COMMIT)
    assert site.main(["--registry", "127.0.0.1:1", "--tag", ROBOT_TAG]) == 1
    assert built == []
    assert "не отвечает" in capsys.readouterr().out


# ── база по хешу входов (#6657): что зовёт prepare_base ──────────────────────────────────────

BASE_COMMAND = ["python3", "scripts/build/build.py", "base", "ros2-zenoh", "--push"]
GENERATOR_ARGUMENTS = [
    site.GENERATOR,
    "--manifest",
    "docker/build-manifest.yaml",
    "--mode",
    "base",
    "--ros-distro",
    "lyrical",
    "--platform",
    "linux/amd64",
]


@pytest.fixture()
def base_calls(monkeypatch: pytest.MonkeyPatch):
    """site.run подставной: генератор отвечает элементом базы, остальные команды только записываются."""
    commands: list[list[str]] = []
    entry = {
        "name": "ros2-zenoh",
        "image": INPUTS_IMAGE,
        "floating_tags": "\n".join(FLOATING_TAGS),
    }

    def fake_run(command: list[str], cwd: Path | None = None, capture: bool = False) -> str:
        commands.append(command)
        if site.GENERATOR in command:
            return json.dumps({"ros2-zenoh": [entry]})
        return ""

    monkeypatch.setattr(site, "run", fake_run)
    return commands, entry


def test_base_of_the_same_inputs_is_not_built_but_the_floating_tags_point_at_it(
    base_calls, registry: Registry, tmp_path: Path
) -> None:
    commands, _entry = base_calls
    registry.tags[site.BASE_REPOSITORY][INPUTS_TAG] = "sha256:inputs"
    outcome = site.prepare_base(
        tmp_path, registry.address, "lyrical", site.BASE_BY_INPUTS, BASE_COMMAND
    )
    assert outcome == site.BaseOutcome("inputs", INPUTS_TAG)
    generator, point = commands
    assert generator[1:] == GENERATOR_ARGUMENTS
    assert point[1:] == [
        site.POINT_TAGS,
        "--image",
        INPUTS_IMAGE,
        *FLOATING_TAGS,
        "--registry-url",
        f"http://{registry.address}",
    ]


def test_base_whose_inputs_are_not_in_the_registry_is_built(
    base_calls, registry: Registry, tmp_path: Path
) -> None:
    commands, _entry = base_calls
    outcome = site.prepare_base(
        tmp_path, registry.address, "lyrical", site.BASE_BY_INPUTS, BASE_COMMAND
    )
    assert outcome == site.BaseOutcome("built", INPUTS_TAG)
    assert commands[1:] == [BASE_COMMAND]


def test_rebuild_base_builds_even_over_the_image_of_its_inputs(
    base_calls, registry: Registry, tmp_path: Path
) -> None:
    commands, _entry = base_calls
    registry.tags[site.BASE_REPOSITORY][INPUTS_TAG] = "sha256:inputs"
    outcome = site.prepare_base(
        tmp_path, registry.address, "lyrical", site.BASE_BUILD, BASE_COMMAND
    )
    assert outcome == site.BaseOutcome("built", INPUTS_TAG)
    # Без кеша: build.py с пропуском по входам (#6665) иначе не стал бы собирать.
    assert commands[1:] == [[*BASE_COMMAND, "--no-cache"]]


def test_commit_older_than_the_inputs_tag_builds_its_base(
    base_calls, registry: Registry, tmp_path: Path
) -> None:
    """Генератор коммита старше #6657 тега входов не называет — база собирается каждый раз, как раньше."""
    commands, entry = base_calls
    del entry["image"]
    del entry["floating_tags"]
    outcome = site.prepare_base(
        tmp_path, registry.address, "lyrical", site.BASE_BY_INPUTS, BASE_COMMAND
    )
    assert outcome == site.BaseOutcome("built", "")
    assert commands[1:] == [BASE_COMMAND]


def test_generator_that_does_not_name_the_base_is_an_error(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    monkeypatch.setattr(site, "run", lambda command, cwd=None, capture=False: "{}")
    with pytest.raises(site.SiteImageError, match="не называет базу ros2-zenoh"):
        site.prepare_base(tmp_path, "127.0.0.1:1", "lyrical", site.BASE_BY_INPUTS, BASE_COMMAND)


def test_keep_base_touches_neither_the_generator_nor_the_registry(
    base_calls, tmp_path: Path
) -> None:
    commands, _entry = base_calls
    outcome = site.prepare_base(
        tmp_path, "127.0.0.1:1", "lyrical", site.BASE_KEEP, BASE_COMMAND
    )
    assert outcome == site.BaseOutcome("kept")
    assert commands == []


# ── настоящий git: рабочее дерево на коммите образа робота ────────────────────────────────────


def _git(repo: Path, *arguments: str) -> str:
    result = subprocess.run(
        ["git", "-c", "user.name=t", "-c", "user.email=t@example.invalid", *arguments],
        cwd=repo,
        check=True,
        capture_output=True,
        text=True,
    )
    return result.stdout.strip()


@pytest.fixture()
def repo(tmp_path: Path) -> tuple[Path, str, Path]:
    """Репозиторий с двумя коммитами. build.py первого пишет в журнал аргументы, каталог и свою метку.

    Генератор и перевод тегов (#6657) тоже пишут в журнал; генератор называет тег входов базы.
    """
    root = tmp_path / "repo"
    log = tmp_path / "build.log"
    (root / "scripts" / "build").mkdir(parents=True)
    (root / "scripts" / "ci").mkdir(parents=True)
    stub = (
        "import json, os, pathlib, sys\n"
        "MARK = 'первый коммит'\n"
        f"with open({str(log)!r}, 'a', encoding='utf-8') as handle:\n"
        "    entry = {'tool': 'build', 'argv': sys.argv[1:], 'cwd': os.getcwd(), 'mark': MARK}\n"
        "    handle.write(json.dumps(entry, ensure_ascii=False) + '\\n')\n"
        "sys.exit(int(os.environ.get('STUB_BUILD_RC', '0')))\n"
    )
    (root / "scripts" / "build" / "build.py").write_text(stub, encoding="utf-8")
    entry = {"name": "ros2-zenoh", "image": INPUTS_IMAGE, "floating_tags": "\n".join(FLOATING_TAGS)}
    logged = (
        "import json, os, sys\n"
        f"with open({str(log)!r}, 'a', encoding='utf-8') as handle:\n"
        "    entry = {'tool': TOOL, 'argv': sys.argv[1:], 'cwd': os.getcwd()}\n"
        "    handle.write(json.dumps(entry, ensure_ascii=False) + '\\n')\n"
    )
    generator = "TOOL = 'gen'\n" + logged + f"print(json.dumps({{'ros2-zenoh': [{entry!r}]}}))\n"
    point = "TOOL = 'point'\n" + logged + "print('ros2-zenoh-lyrical-amd64: уже sha256:inputs')\n"
    (root / "scripts" / "ci" / "gen_build_matrix.py").write_text(generator, encoding="utf-8")
    (root / "scripts" / "ci" / "point_base_tags.py").write_text(point, encoding="utf-8")
    _git(root, "init", "--quiet", "--initial-branch=develop")
    _git(root, "add", "-A")
    _git(root, "commit", "--quiet", "-m", "first")
    first = _git(root, "rev-parse", "HEAD")
    second_stub = stub.replace("первый коммит", "второй коммит")
    (root / "scripts" / "build" / "build.py").write_text(second_stub, encoding="utf-8")
    _git(root, "commit", "--quiet", "-am", "second")
    return root, first, log


def _entries(log: Path, tool: str = "build") -> list[dict]:
    """Записи журнала одного подставного скрипта: build.py, генератора (gen) или перевода тегов (point)."""
    if not log.exists():
        return []
    entries = [json.loads(line) for line in log.read_text(encoding="utf-8").splitlines()]
    return [entry for entry in entries if entry["tool"] == tool]


def test_default_tag_is_the_last_commit_of_the_branch(repo) -> None:
    """Правка только консоли сборку робота не запускает (site_only, #5848): тег по умолчанию — HEAD, а не пин робота."""
    root, first, _log = repo
    head = _git(root, "rev-parse", "HEAD")
    assert head != first
    tag = site.head_tag(root)
    assert tag == "dev-" + _git(root, "rev-parse", "--short=7", "HEAD")
    assert site.resolve_commit(root, site.commit_of(tag)) == head


def test_default_tag_outside_a_clone_is_refused(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    outside = tmp_path / "not-a-clone"
    outside.mkdir()
    # git не ищет репозиторий выше tmp_path, даже если тест запущен внутри чужого клона.
    monkeypatch.setenv("GIT_CEILING_DIRECTORIES", str(tmp_path))
    with pytest.raises(site.SiteImageError, match="--tag dev-<коммит>"):
        site.head_tag(outside)


def test_commit_is_found_by_its_short_name_and_a_missing_one_is_refused(repo) -> None:
    root, first, _log = repo
    assert site.resolve_commit(root, first[:7]) == first
    with pytest.raises(site.SiteImageError, match="нет в этом клоне"):
        site.resolve_commit(root, "0123abc")


def test_build_runs_the_builder_of_the_robot_commit_in_a_temporary_tree(
    repo, registry: Registry
) -> None:
    root, first, log = repo
    outcome = site.build(root, first, ROBOT_TAG, registry.address, "lyrical", site.BASE_BY_INPUTS)
    assert outcome == site.BaseOutcome("built", INPUTS_TAG), "образа входов в реестре нет — база собирается"
    base, service = _entries(log)
    (generator,) = _entries(log, "gen")
    assert generator["argv"] == GENERATOR_ARGUMENTS[1:]
    assert generator["cwd"] == base["cwd"], "тег входов называет генератор того же коммита"
    common = [
        "--platform",
        "linux/amd64",
        "--registry",
        registry.address,
        "--ros-distro",
        "lyrical",
        "--push",
    ]
    assert base["argv"] == ["base", "ros2-zenoh", *common]
    assert service["argv"] == ["service", "quest", "--docker-tag", ROBOT_TAG, *common]
    # Исходники — коммит образа робота, а не рабочий каталог (в нём build.py уже от второго коммита).
    assert base["mark"] == service["mark"] == "первый коммит"
    assert Path(base["cwd"]).resolve() != root.resolve()
    assert (
        _git(root, "worktree", "list").count("\n") == 0
    ), "временное рабочее дерево убрано"
    assert not Path(base["cwd"]).exists()
    assert (
        _git(root, "rev-parse", "--abbrev-ref", "HEAD") == "develop"
    ), "рабочий каталог не переключён"


def test_base_is_skipped_on_request(repo) -> None:
    root, first, log = repo
    outcome = site.build(root, first, ROBOT_TAG, "127.0.0.1:5000", "lyrical", site.BASE_KEEP)
    assert outcome == site.BaseOutcome("kept")
    assert [entry["argv"][0] for entry in _entries(log)] == ["service"]
    assert _entries(log, "gen") == []


def test_base_of_the_same_inputs_is_not_built_in_the_temporary_tree(
    repo, registry: Registry
) -> None:
    """#6657: тег входов уже в реестре — плавающие теги на него переводит скрипт того же коммита, базы нет."""
    root, first, log = repo
    registry.tags[site.BASE_REPOSITORY][INPUTS_TAG] = "sha256:inputs"
    outcome = site.build(root, first, ROBOT_TAG, registry.address, "lyrical", site.BASE_BY_INPUTS)
    assert outcome == site.BaseOutcome("inputs", INPUTS_TAG)
    assert [entry["argv"][0] for entry in _entries(log)] == ["service"]
    (point,) = _entries(log, "point")
    assert point["argv"] == [
        "--image",
        INPUTS_IMAGE,
        *FLOATING_TAGS,
        "--registry-url",
        f"http://{registry.address}",
    ]
    assert point["cwd"] == _entries(log)[0]["cwd"]


def test_failed_build_is_an_error_and_the_tree_is_still_removed(
    repo, monkeypatch: pytest.MonkeyPatch
) -> None:
    root, first, log = repo
    monkeypatch.setenv("STUB_BUILD_RC", "3")
    with pytest.raises(site.SiteImageError, match="кодом 3"):
        site.build(root, first, ROBOT_TAG, "127.0.0.1:5000", "lyrical", site.BASE_BUILD)
    assert len(_entries(log)) == 1, "после отказа базы служба не собирается"
    assert _git(root, "worktree", "list").count("\n") == 0


def test_service_is_built_again_when_the_network_failed(repo, monkeypatch: pytest.MonkeyPatch) -> None:
    root, first, log = repo
    pauses = []

    def network_is_back(seconds: float) -> None:
        pauses.append(seconds)
        monkeypatch.setenv("STUB_BUILD_RC", "0")

    monkeypatch.setattr(site.time, "sleep", network_is_back)
    monkeypatch.setenv("STUB_BUILD_RC", "1")
    outcome = site.build(root, first, ROBOT_TAG, "127.0.0.1:5000", "lyrical", site.BASE_KEEP)
    assert outcome == site.BaseOutcome("kept")
    assert len(_entries(log)) == 2 and pauses == [site.SERVICE_PAUSES_S[0]]


def test_service_that_never_builds_is_an_error(repo, monkeypatch: pytest.MonkeyPatch) -> None:
    root, first, log = repo
    monkeypatch.setattr(site.time, "sleep", lambda seconds: None)
    monkeypatch.setenv("STUB_BUILD_RC", "1")
    with pytest.raises(site.SiteImageError, match="кодом 1"):
        site.build(root, first, ROBOT_TAG, "127.0.0.1:5000", "lyrical", site.BASE_KEEP)
    assert len(_entries(log)) == 1 + len(site.SERVICE_PAUSES_S)
    assert _git(root, "worktree", "list").count("\n") == 0


# ── workflow ──────────────────────────────────────────────────────────────────────────────────


def _run_blocks(node) -> list[str]:
    """Все строки под ключом `run` в произвольно вложенном YAML."""
    blocks: list[str] = []
    if isinstance(node, dict):
        for key, value in node.items():
            if key == "run" and isinstance(value, str):
                blocks.append(value)
            else:
                blocks.extend(_run_blocks(value))
    elif isinstance(node, list):
        for item in node:
            blocks.extend(_run_blocks(item))
    return blocks


def test_workflow_runs_the_script_on_a_full_clone_and_writes_no_pins() -> None:
    text = WORKFLOW.read_text(encoding="utf-8")
    workflow = yaml.safe_load(text)
    job = workflow["jobs"]["build-site-image"]
    assert job["runs-on"] == ["self-hosted", "rob-box"]
    checkout = next(
        step
        for step in job["steps"]
        if str(step.get("uses", "")).startswith("actions/checkout@")
    )
    assert checkout["with"]["fetch-depth"] == 0, "коммит образа робота ищется в истории"
    blocks = _run_blocks(workflow)
    call = 'python3 scripts/ci/build_site_image.py "${arguments[@]}" --summary "$GITHUB_STEP_SUMMARY"'
    assert any(call in block for block in blocks)
    # Входы идут в шаг через env, а не подстановкой в текст оболочки.
    assert not [block for block in blocks if "${{" in block]
    assert "image-versions.sh" not in text, "пины образов робота этот workflow не пишет"
    assert workflow["permissions"] == {"contents": "read"}
    assert workflow["concurrency"]["cancel-in-progress"] is False


def test_workflow_passes_the_base_rebuild_on_request_only() -> None:
    """#6657: базу с теми же входами workflow не пересобирает, пока об этом не попросили входом rebuild_base."""
    workflow = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))
    # PyYAML читает ключ `on` как True.
    rebuild_base = workflow[True]["workflow_dispatch"]["inputs"]["rebuild_base"]
    assert rebuild_base["type"] == "boolean" and rebuild_base["default"] is False
    step = next(
        step
        for step in workflow["jobs"]["build-site-image"]["steps"]
        if "build_site_image.py" in step.get("run", "")
    )
    assert step["env"]["REBUILD_BASE"] == "${{ inputs.rebuild_base }}"
    assert 'if [ "$REBUILD_BASE" = "true" ]; then\n  arguments+=(--rebuild-base)' in step["run"]
