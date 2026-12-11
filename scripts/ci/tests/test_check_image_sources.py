"""Деплой сверяет исходники образа с выкатываемым чекаутом (issue #5286).

Предмет — scripts/ci/check_image_sources.py и шаг preflight в "L: Deploy and Verify".
08.12.2026 develop три минуты был в состоянии «дерево поведения nav2 новое, образ со
старым плагином узлов»: деплой в это окно оставил бы робота без навигации, а проверял
он только наличие тега в реестре (#5110).

Тесты не ходят в настоящий GitHub. Репозиторий — настоящий git во временном каталоге;
мелкий чекаут — настоящий `git clone --depth 1`; GitHub — http.server на 127.0.0.1,
который отвечает на те же два запроса из того же репозитория (идентификаторы объектов
настоящие). Совпадение ответа настоящего GitHub с `git rev-parse` проверено руками
10.12.2026 (docker/main/nav2 в 0f023c4 → 6a64bbb49b8e) — это источник факта, не
зависимость тестов.
"""

from __future__ import annotations

import http.server
import importlib.util
import json
import os
import subprocess
import sys
import threading
import urllib.parse
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "scripts" / "ci" / "check_image_sources.py"
WORKFLOW = ROOT / ".github" / "workflows" / "L-Deploy and Verify.yml"
REAL_MANIFEST = ROOT / "docker" / "build-manifest.yaml"

_SPEC = importlib.util.spec_from_file_location("check_image_sources_under_test", SCRIPT)
assert _SPEC is not None and _SPEC.loader is not None, f"{SCRIPT}: spec failed"
check_image_sources = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(check_image_sources)  # type: ignore[union-attr]

MANIFEST = """\
version: 1
pis:
  main:
    services:
      nav2:
        dockerfile: docker/main/nav2/Dockerfile
        build_context: docker/main/nav2
        base:
          family: ros2-zenoh
        tag:
          ros_distro: true
        image_versions: NAV2_TAG
        sources: [docker/main/nav2]
      lslidar:
        dockerfile: docker/main/lslidar/Dockerfile
        build_context: docker/main
        base:
          family: pcl
        tag:
          ros_distro: true
        image_versions: LSLIDAR_TAG
"""

GIT_ENV = {
    "GIT_AUTHOR_NAME": "test",
    "GIT_AUTHOR_EMAIL": "test@example.invalid",
    "GIT_COMMITTER_NAME": "test",
    "GIT_COMMITTER_EMAIL": "test@example.invalid",
}


def _git(cwd: Path, *args: str) -> str:
    proc = subprocess.run(
        ["git", "-c", "core.autocrlf=false", "-c", "commit.gpgsign=false", *args],
        cwd=cwd,
        env={**os.environ, **GIT_ENV},
        capture_output=True,
        text=True,
        encoding="utf-8",
    )
    assert proc.returncode == 0, f"git {' '.join(args)}: {proc.stdout}{proc.stderr}"
    return proc.stdout.strip()


def _write(repo: Path, relative: str, text: str) -> None:
    path = repo / relative
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(text.encode("utf-8"))


def _commit(repo: Path, message: str) -> str:
    _git(repo, "add", "-A")
    _git(repo, "commit", "-q", "-m", message)
    return _git(repo, "rev-parse", "HEAD")


def _pin(repo: Path, value: str, tag: str = "dev") -> None:
    """Файл пинов, как его оставляет сборка: читается с диска, не из git."""
    _write(
        repo,
        f"docker/main/.image-versions.{tag}",
        f"# Main Pi image versions\n\nLSLIDAR_TAG={value}\nNAV2_TAG={value}\n",
    )


class Origin:
    """Репозиторий-источник: сборка образа, затем правки рядом и в исходниках образа."""

    def __init__(self, tmp_path: Path) -> None:
        self.path = tmp_path / "origin"
        self.path.mkdir()
        _git(self.path, "init", "-q", "-b", "main")
        _write(self.path, "docker/build-manifest.yaml", MANIFEST)
        _write(
            self.path,
            "docker/main/nav2/Dockerfile",
            "FROM base\nCOPY plugin.cpp /src/\n",
        )
        _write(self.path, "docker/main/nav2/plugin.cpp", "// узел WouldSpin\n")
        _write(self.path, "docker/main/config/tree.xml", "<WouldSpin/>\n")
        _write(self.path, "docker/main/.image-versions.dev", "NAV2_TAG=dev-0000000\n")
        self.built = _commit(self.path, "fix(nav2): сборка образа идёт с этого коммита")

    def edit_beside_sources(self) -> str:
        """Правки рядом с исходниками образа: пин сборки и дерево из чекаута."""
        _pin(self.path, f"dev-{self.built[:7]}")
        _write(self.path, "docker/main/config/tree.xml", "<WouldSpin/>\n<Wait/>\n")
        return _commit(self.path, "ci: main SHA tags; дерево поведения")

    def edit_sources(self) -> str:
        """Правка исходников образа без пересборки: новый узел дерева в плагине."""
        _write(
            self.path, "docker/main/nav2/plugin.cpp", "// узлы WouldSpin и TurnSpin\n"
        )
        _write(self.path, "docker/main/nav2/turn_spin.patch", "--- a\n+++ b\n")
        _write(self.path, "docker/main/config/tree.xml", "<TurnSpin/>\n")
        return _commit(self.path, "fix(nav2): TurnSpin в дереве и в плагине")


@pytest.fixture
def origin(tmp_path):
    return Origin(tmp_path)


def _shallow(origin: Origin, tmp_path: Path) -> Path:
    """Чекаут деплоя: actions/checkout с fetch-depth: 1 — только вершина ветки."""
    target = tmp_path / "shallow"
    _git(
        tmp_path,
        "clone",
        "-q",
        "--depth",
        "1",
        "--branch",
        "main",
        origin.path.as_uri(),
        str(target),
    )
    return target


class _ApiHandler(http.server.BaseHTTPRequestHandler):
    """Два запроса REST GitHub, ответы — из репозитория origin."""

    def do_GET(self):  # noqa: N802 — API http.server
        server = self.server
        server.requests.append((self.path, self.headers.get("Authorization")))
        if server.failures_left > 0:
            server.failures_left -= 1
            return self._send(
                server.failure_status, {"message": server.failure_message}
            )
        parsed = urllib.parse.urlsplit(self.path)
        route = urllib.parse.unquote(parsed.path)
        prefix = "/repos/krikz/rob_box_project/"
        if not route.startswith(prefix):
            return self._send(404, {"message": "Not Found"})
        route = route[len(prefix) :]
        if route.startswith("commits/"):
            return self._commit(route[len("commits/") :])
        if route == "contents" or route.startswith("contents/"):
            ref = urllib.parse.parse_qs(parsed.query).get("ref", [""])[0]
            return self._contents(route[len("contents") :].strip("/"), ref)
        return self._send(404, {"message": "Not Found"})

    def _run(self, *args: str) -> subprocess.CompletedProcess:
        return subprocess.run(
            ["git", "-C", str(self.server.origin), *args],
            capture_output=True,
            text=True,
            encoding="utf-8",
        )

    def _commit(self, commit: str) -> None:
        proc = self._run("rev-parse", "--verify", "--quiet", f"{commit}^{{commit}}")
        if proc.returncode != 0:
            return self._send(422, {"message": f"No commit found for SHA: {commit}"})
        sha = proc.stdout.strip()
        date = self._run("show", "-s", "--format=%cI", sha).stdout.strip()
        return self._send(200, {"sha": sha, "commit": {"committer": {"date": date}}})

    def _contents(self, path: str, ref: str) -> None:
        proc = self._run("ls-tree", "-z", ref, *([f"{path}/"] if path else []))
        if proc.returncode != 0 or not proc.stdout:
            return self._send(404, {"message": "Not Found"})
        entries = []
        for record in proc.stdout.split("\0"):
            if "\t" not in record:
                continue
            meta, entry_path = record.split("\t", 1)
            _mode, kind, sha = meta.split()
            entries.append(
                {
                    "name": entry_path.rsplit("/", 1)[-1],
                    "path": entry_path,
                    "sha": sha,
                    "type": "dir" if kind == "tree" else "file",
                }
            )
        return self._send(200, entries)

    def _send(self, status: int, payload) -> None:
        body = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *args):  # тишина в выводе pytest
        pass


@pytest.fixture
def github(monkeypatch):
    """github(origin) → сервер с полями requests, failures_left; адрес уходит в GITHUB_API_URL."""
    servers = []
    monkeypatch.setattr(check_image_sources, "RETRY_DELAYS", (0.0, 0.0))
    monkeypatch.setenv("GITHUB_REPOSITORY", "krikz/rob_box_project")
    monkeypatch.delenv("GITHUB_TOKEN", raising=False)
    monkeypatch.delenv("GH_TOKEN", raising=False)

    def start(origin: Origin):
        server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), _ApiHandler)
        server.origin = origin.path
        server.requests = []
        server.failures_left = 0
        server.failure_status = 502
        server.failure_message = "Bad Gateway"
        threading.Thread(target=server.serve_forever, daemon=True).start()
        servers.append(server)
        monkeypatch.setenv(
            "GITHUB_API_URL", f"http://127.0.0.1:{server.server_address[1]}"
        )
        return server

    yield start
    for server in servers:
        server.shutdown()
        server.server_close()


@pytest.fixture
def offline(monkeypatch):
    """Сеть не нужна: адрес GitHub — закрытый порт, обращение к нему сделало бы тест красным."""
    monkeypatch.setattr(check_image_sources, "RETRY_DELAYS", (0.0, 0.0))
    monkeypatch.setenv("GITHUB_API_URL", "http://127.0.0.1:1")
    monkeypatch.setenv("GITHUB_REPOSITORY", "krikz/rob_box_project")
    monkeypatch.delenv("GITHUB_TOKEN", raising=False)
    monkeypatch.delenv("GH_TOKEN", raising=False)


def _run(repo: Path, capsys, tag: str = "dev") -> tuple[int, str]:
    code = check_image_sources.main(["--image-tag", tag, "--repo-root", str(repo)])
    return code, capsys.readouterr().out


# --- коммит образа есть в чекауте: сеть не нужна ---------------------------------


def test_sources_unchanged_since_build_pass(origin, offline, capsys):
    """После сборки менялись пин и дерево из чекаута, исходники образа — нет: деплой идёт.

    Проверка «последняя правка каталога — предок коммита образа» на широком контексте
    сборки давала здесь ложную тревогу (#5286, таблица прикидки): пин пишет сам коммит тега.
    """
    origin.edit_beside_sources()

    code, out = _run(origin.path, capsys)

    assert code == 0, out
    assert f"NAV2_TAG=dev-{origin.built[:7]}" in out
    assert "совпадает" in out
    assert "::error" not in out


def test_sources_changed_without_rebuild_stop_the_deploy(origin, offline, capsys):
    """Окно 08.12.2026: дерево и плагин уже новые, пин — на образ со старым плагином."""
    origin.edit_beside_sources()
    head = origin.edit_sources()

    code, out = _run(origin.path, capsys)

    assert code == 1, out
    error = next(line for line in out.splitlines() if line.startswith("::error"))
    assert "title=Deploy preflight (#5286)" in error
    assert f"NAV2_TAG=dev-{origin.built[:7]}" in error
    assert f"собран из коммита {origin.built[:7]}" in error
    assert f"чекауте {head[:7]}" in error
    assert "docker/main/nav2" in error
    # Что делать — названо входами "L: Build Single Service".
    assert "pi_type=main, service=nav2" in error
    assert "на платах ничего не тронуто" in error
    # Чем отличается — по именам, чтобы не искать руками.
    assert "изменены: plugin.cpp" in out
    assert "есть только в чекауте: turn_spin.patch" in out
    assert "образов из других исходников 1" in out


def test_revert_of_the_change_is_fresh_again(origin, offline, capsys):
    """Откат правки возвращает то же содержимое — образ снова годится, хотя история ушла вперёд."""
    origin.edit_beside_sources()
    origin.edit_sources()
    _git(origin.path, "revert", "--no-edit", "HEAD")

    code, out = _run(origin.path, capsys)

    assert code == 0, out


def test_image_built_from_a_branch_that_was_squashed_passes(origin, offline, capsys):
    """Образ собран с ветки, в develop она влита squash-коммитом: коммит образа не предок
    HEAD, но исходники те же. Сверка по содержимому это пропускает, сверка по истории — нет.
    """
    _git(origin.path, "checkout", "-q", "-b", "feature")
    _write(origin.path, "docker/main/nav2/plugin.cpp", "// узлы WouldSpin и TurnSpin\n")
    built_on_branch = _commit(origin.path, "fix(nav2): TurnSpin (ветка)")
    _git(origin.path, "checkout", "-q", "main")
    _write(origin.path, "docker/main/nav2/plugin.cpp", "// узлы WouldSpin и TurnSpin\n")
    _commit(origin.path, "fix(nav2): TurnSpin (#1)")
    _pin(origin.path, f"dev-{built_on_branch[:7]}")
    merge_base = _git(origin.path, "merge-base", "HEAD", built_on_branch)
    assert merge_base != built_on_branch, "коммит образа не должен быть предком HEAD"

    code, out = _run(origin.path, capsys)

    assert code == 0, out


def test_source_path_missing_at_the_image_commit_is_stale(origin, offline, capsys):
    """Путь из sources появился после сборки: в образе его содержимого быть не может."""
    origin.edit_beside_sources()
    manifest = MANIFEST.replace(
        "sources: [docker/main/nav2]", "sources: [docker/main/nav2, docker/main/bt]"
    )
    _write(origin.path, "docker/build-manifest.yaml", manifest)
    _write(origin.path, "docker/main/bt/nodes.cpp", "// новые узлы\n")
    _commit(origin.path, "feat(nav2): узлы дерева отдельным каталогом")

    code, out = _run(origin.path, capsys)

    assert code == 1, out
    assert "docker/main/bt: в коммите образа этого пути ещё нет" in out
    error = next(line for line in out.splitlines() if line.startswith("::error"))
    assert "docker/main/bt" in error and "docker/main/nav2," not in error


@pytest.mark.parametrize("pin", ["dev", "latest", "dev-", "dev-notahex", "0f023c4"])
def test_pin_without_build_commit_fails_closed(origin, offline, capsys, pin):
    """Плавающий тег не говорит, из чего собран образ: это отказ, а не «свежий»."""
    _pin(origin.path, pin)

    code, out = _run(origin.path, capsys)

    assert code == 1, out
    assert "без коммита сборки" in out
    assert "не удалось сверить 1" in out


def test_missing_pin_line_fails_closed(origin, offline, capsys):
    _write(origin.path, "docker/main/.image-versions.dev", "LSLIDAR_TAG=dev-0f023c4\n")

    code, out = _run(origin.path, capsys)

    assert code == 1, out
    assert "нет строки NAV2_TAG=" in out


def test_missing_pin_file_for_the_tag_fails_closed(origin, offline, capsys):
    origin.edit_beside_sources()

    code, out = _run(origin.path, capsys, tag="latest")

    assert code == 1, out
    assert "docker/main/.image-versions.latest нет строки NAV2_TAG=" in out


def test_source_path_missing_in_checkout_is_a_manifest_error(origin, offline, capsys):
    """Опечатка в sources не должна тихо выключить сверку."""
    origin.edit_beside_sources()
    _write(
        origin.path,
        "docker/build-manifest.yaml",
        MANIFEST.replace("[docker/main/nav2]", "[docker/main/nav3]"),
    )
    _commit(origin.path, "ci: опечатка в sources")

    code, out = _run(origin.path, capsys)

    assert code == 2, out
    assert "::error" in out and "docker/main/nav3" in out


def test_manifest_without_sources_says_so(origin, offline, capsys):
    origin.edit_beside_sources()
    _write(
        origin.path,
        "docker/build-manifest.yaml",
        MANIFEST.replace("        sources: [docker/main/nav2]\n", ""),
    )
    _commit(origin.path, "ci: без sources")

    code, out = _run(origin.path, capsys)

    assert code == 0, out
    assert "сверять нечего" in out


def test_not_a_git_checkout_is_an_error(tmp_path, offline, capsys):
    _write(tmp_path, "docker/build-manifest.yaml", MANIFEST)
    _pin(tmp_path, "dev-0f023c4")

    code, out = _run(tmp_path, capsys)

    assert code == 2, out
    assert "::error" in out


# --- мелкий чекаут деплоя: коммита образа нет, дерево спрашивается у GitHub -------


def test_shallow_checkout_asks_github_and_passes(origin, github, tmp_path, capsys):
    """fetch-depth: 1 — в чекауте только вершина ветки; коммит образа — у GitHub."""
    origin.edit_beside_sources()
    server = github(origin)
    checkout = _shallow(origin, tmp_path)
    probe = subprocess.run(
        ["git", "-C", str(checkout), "cat-file", "-e", f"{origin.built}^{{commit}}"]
    )
    assert probe.returncode != 0, "в мелком чекауте не должно быть коммита образа"

    code, out = _run(checkout, capsys)

    assert code == 0, out
    assert "совпадает" in out
    paths = [path for path, _ in server.requests]
    assert paths == [
        f"/repos/krikz/rob_box_project/commits/{origin.built[:7]}",
        f"/repos/krikz/rob_box_project/contents/docker/main?ref={origin.built}",
    ]


def test_shallow_checkout_with_changed_sources_stops_and_names_files(
    origin, github, tmp_path, capsys
):
    origin.edit_beside_sources()
    origin.edit_sources()
    github(origin)
    checkout = _shallow(origin, tmp_path)

    code, out = _run(checkout, capsys)

    assert code == 1, out
    assert "изменены: plugin.cpp" in out
    assert "есть только в чекауте: turn_spin.patch" in out
    assert any(line.startswith("::error") for line in out.splitlines())


def test_token_goes_to_github_as_bearer_and_is_optional(
    origin, github, tmp_path, capsys, monkeypatch
):
    origin.edit_beside_sources()
    server = github(origin)
    checkout = _shallow(origin, tmp_path)

    assert _run(checkout, capsys)[0] == 0
    assert {header for _, header in server.requests} == {None}

    server.requests.clear()
    monkeypatch.setenv("GITHUB_TOKEN", "t0ken")
    code, out = _run(checkout, capsys)

    assert code == 0, out
    assert {header for _, header in server.requests} == {"Bearer t0ken"}
    assert "t0ken" not in out


def test_commit_unknown_to_github_fails_closed(origin, github, tmp_path, capsys):
    """Образ собран с ветки, которой больше нет: из чего он собран, узнать нельзя."""
    origin.edit_beside_sources()
    github(origin)
    checkout = _shallow(origin, tmp_path)
    _pin(checkout, "dev-deadbee")

    code, out = _run(checkout, capsys)

    assert code == 1, out
    assert "коммита deadbee в krikz/rob_box_project нет" in out
    assert "не удалось сверить 1" in out


def test_github_unreachable_fails_closed(origin, offline, tmp_path, capsys):
    """GitHub не ответил — это не «свежий»."""
    origin.edit_beside_sources()
    checkout = _shallow(origin, tmp_path)

    code, out = _run(checkout, capsys)

    assert code == 1, out
    assert "не ответил за 3 попытки" in out
    assert any(line.startswith("::error") for line in out.splitlines())


def test_transient_server_errors_are_retried(origin, github, tmp_path, capsys):
    origin.edit_beside_sources()
    server = github(origin)
    server.failures_left = 2
    checkout = _shallow(origin, tmp_path)

    code, out = _run(checkout, capsys)

    assert code == 0, out
    assert len(server.requests) == 4  # две неудачи, затем коммит и список


def test_rate_limit_is_reported_with_github_words(origin, github, tmp_path, capsys):
    origin.edit_beside_sources()
    server = github(origin)
    server.failures_left = 10
    server.failure_status = 403
    server.failure_message = "API rate limit exceeded"
    checkout = _shallow(origin, tmp_path)

    code, out = _run(checkout, capsys)

    assert code == 1, out
    assert "HTTP 403" in out and "API rate limit exceeded" in out
    assert (
        len(server.requests) == 1
    ), "403 — ответ GitHub, а не сбой сети: повторять нечего"


# --- запуск как в workflow -------------------------------------------------------


def test_cli_runs_as_a_script_from_another_directory(origin, tmp_path):
    """Шаг деплоя зовёт `python3 scripts/ci/check_image_sources.py`: импорт читателя
    манифеста не должен зависеть от текущего каталога."""
    origin.edit_beside_sources()
    env = {
        **os.environ,
        "GITHUB_API_URL": "http://127.0.0.1:1",
        "PYTHONIOENCODING": "utf-8",
    }

    proc = subprocess.run(
        [
            sys.executable,
            str(SCRIPT),
            "--image-tag",
            "dev",
            "--repo-root",
            str(origin.path),
        ],
        cwd=tmp_path,
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=120,
    )

    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert "все собраны из исходников чекаута" in proc.stdout


def test_cli_without_tag_is_a_usage_error(monkeypatch, capsys):
    monkeypatch.delenv("IMAGE_TAG", raising=False)

    assert check_image_sources.main([]) == 2
    assert "--image-tag" in capsys.readouterr().err


def test_image_tag_defaults_to_environment(origin, offline, tmp_path):
    origin.edit_beside_sources()
    env = {**os.environ, "IMAGE_TAG": "dev", "PYTHONIOENCODING": "utf-8"}

    proc = subprocess.run(
        [sys.executable, str(SCRIPT), "--repo-root", str(origin.path)],
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=120,
    )

    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert ".image-versions.dev" in proc.stdout


# --- настоящий манифест и настоящий workflow --------------------------------------


def test_real_manifest_guards_nav2_by_its_whole_build_context():
    """nav2 — сервис, у которого расхождение ломает робота молча (узлы дерева в образе,
    дерево в чекауте). Его sources обязаны накрывать весь контекст сборки с Dockerfile.
    """
    manifest = check_image_sources.gen_build_matrix.load_manifest(REAL_MANIFEST)
    targets = {
        service: (pi_name, variable, sources)
        for pi_name, service, variable, sources in check_image_sources.gen_build_matrix.services_with_sources(
            manifest
        )
    }

    assert "nav2" in targets, "у nav2 пропало поле sources — сверка #5286 выключена"
    pi_name, variable, sources = targets["nav2"]
    assert (pi_name, variable) == ("main", "NAV2_TAG")
    nav2 = manifest["pis"]["main"]["services"]["nav2"]
    assert nav2["build_context"] in sources
    assert any(nav2["dockerfile"].startswith(path + "/") for path in sources)
    # Узлы дерева поведения, ради которых сверка заведена, лежат внутри sources.
    assert (ROOT / "docker" / "main" / "nav2" / "would_spin_on_stall.cpp").is_file()
    for service, (_pi, _variable, paths) in targets.items():
        for path in paths:
            assert (
                ROOT / path
            ).exists(), f"{service}: путь {path} из sources не существует"


def test_real_pin_files_carry_a_build_commit_for_guarded_services():
    """Пин сервиса со сверкой обязан иметь вид <тег>-<коммит> во всех трёх окружениях:
    с плавающим пином деплой этого окружения остановится на сверке."""
    manifest = check_image_sources.gen_build_matrix.load_manifest(REAL_MANIFEST)
    checked = 0
    for (
        pi_name,
        service,
        variable,
        _sources,
    ) in check_image_sources.gen_build_matrix.services_with_sources(manifest):
        for pin_file in sorted((ROOT / "docker" / pi_name).glob(".image-versions.*")):
            pin = check_image_sources.read_pin(pin_file, variable)
            assert pin is not None, f"{pin_file}: нет {variable} ({service})"
            assert check_image_sources.PIN_RE.match(
                pin
            ), f"{pin_file}: {variable}={pin} без коммита"
            checked += 1
    assert checked >= 3, f"проверено только {checked} пинов"


def test_workflow_runs_the_check_before_any_ssh_in_every_mode():
    """Шаг стоит после Setup (там появляется IMAGE_TAG), до первого ssh и до остановки
    контейнеров; условия `if` у него нет — он идёт при любом registry_source и в dry_run.
    """
    data = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))
    steps = [step for job in data["jobs"].values() for step in job.get("steps", [])]
    names = [step.get("name", "") for step in steps]
    found = [
        index
        for index, step in enumerate(steps)
        if "check_image_sources.py" in str(step.get("run", ""))
    ]
    assert (
        len(found) == 1
    ), "ожидался ровно один шаг с scripts/ci/check_image_sources.py"
    index = found[0]
    step = steps[index]

    assert "#5286" in step["name"]
    assert "if" not in step, "сверка не должна зависеть от registry_source и dry_run"
    assert '--image-tag "${{ env.IMAGE_TAG }}"' in step["run"]
    assert step["env"]["GITHUB_TOKEN"] == "${{ github.token }}"
    setup = next(
        i for i, candidate in enumerate(steps) if candidate.get("id") == "setup"
    )
    assert setup < index, "IMAGE_TAG появляется в шаге Setup"
    assert index < names.index(
        "Verify SSH Tools and Connectivity"
    ), "сверка обязана идти до первого ssh"
    for gate in (
        "[Vision Pi] Stop Containers",
        "[Sound Pi] Stop Containers",
        "[Main Pi] Stop Containers",
    ):
        assert index < names.index(gate), f"сверка обязана идти до {gate}"
    # Чтение репозитория токену разрешено.
    permissions = data["jobs"]["deploy-and-verify"]["permissions"]
    assert permissions.get("contents") == "read"


def test_deploy_form_does_not_default_to_an_environment_the_check_stops():
    """Форма деплоя по умолчанию не выбирает окружение, которое сверка останавливает.

    До 11.12.2026 умолчанием было production. Его пин nav2 (.image-versions.latest) — от
    октября, исходники docker/main/nav2 с тех пор менялись: сверка останавливает такой
    деплой до ssh (сухие прогоны 48665201541 и 48665098175). Решение владельца 11.12:
    умолчание — staging, production выбирается явно.
    """
    data = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))
    triggers = data.get("on", data.get(True))  # PyYAML читает ключ `on` как True
    environment = triggers["workflow_dispatch"]["inputs"]["environment"]

    assert environment["default"] == "staging"
    assert {"production", "staging"} <= set(environment["options"])
