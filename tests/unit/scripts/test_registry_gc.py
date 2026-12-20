"""#5938: сборка мусора реестра — проверка --delete-untagged и порядок в cleanup_registry.sh.

Хранилище реестра (registry:2, драйвер filesystem) собирается в tmp_path: ревизии манифестов, теги, блобы.
Блок сборки мусора в cleanup_registry.sh гоняется с заглушкой docker, которая пишет вызовы в файл.
"""

from __future__ import annotations

import hashlib
import importlib.util
import json
import os
import shutil
import stat
import subprocess
import sys
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
GUARD = ROOT / "docker/build/scripts/registry_gc_guard.py"
SCRIPT = ROOT / "docker/build/scripts/cleanup_registry.sh"
SPEC = importlib.util.spec_from_file_location("registry_gc_guard", GUARD)
guard = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = guard  # dataclass ищет свой модуль в sys.modules
SPEC.loader.exec_module(guard)

MT_DOCKER_IMAGE = "application/vnd.docker.distribution.manifest.v2+json"
MT_OCI_INDEX = "application/vnd.oci.image.index.v1+json"
MT_OCI_IMAGE = "application/vnd.oci.image.manifest.v1+json"
LOCAL = "registry.example:5000/"


class Storage:
    """Хранилище реестра: <root>/docker/registry/v2/{repositories,blobs}."""

    def __init__(self, root: Path):
        self.root = root
        self.v2 = root / "docker" / "registry" / "v2"
        (self.v2 / "repositories").mkdir(parents=True)

    def blob(self, data: bytes) -> str:
        digest = "sha256:" + hashlib.sha256(data).hexdigest()
        path = self.v2 / "blobs" / "sha256" / digest[7:9] / digest[7:] / "data"
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
        return digest

    def revision(self, repo: str, digest: str) -> None:
        path = (
            self.v2
            / "repositories"
            / repo
            / "_manifests"
            / "revisions"
            / "sha256"
            / digest[7:]
        )
        path.mkdir(parents=True, exist_ok=True)
        (path / "link").write_text(digest, encoding="utf-8")

    def tag(self, repo: str, tag: str, digest: str) -> None:
        tag_dir = self.v2 / "repositories" / repo / "_manifests" / "tags" / tag
        (tag_dir / "current").mkdir(parents=True, exist_ok=True)
        (tag_dir / "current" / "link").write_text(digest, encoding="utf-8")
        index = tag_dir / "index" / "sha256" / digest[7:]
        index.mkdir(parents=True, exist_ok=True)
        (index / "link").write_text(digest, encoding="utf-8")

    def manifest(self, repo: str, body: dict, tags: tuple[str, ...] = ()) -> str:
        digest = self.blob(json.dumps(body, sort_keys=True).encode())
        self.revision(repo, digest)
        for tag in tags:
            self.tag(repo, tag, digest)
        return digest

    def image(self, repo: str, name: str, tags: tuple[str, ...] = ()) -> str:
        config = self.blob(
            json.dumps({"created": "2026-12-16T00:00:00Z", "name": name}).encode()
        )
        layer = self.blob(f"layer of {name}".encode())
        body = {
            "schemaVersion": 2,
            "mediaType": MT_DOCKER_IMAGE,
            "config": {
                "mediaType": "application/vnd.docker.container.image.v1+json",
                "digest": config,
            },
            "layers": [
                {
                    "mediaType": "application/vnd.docker.image.rootfs.diff.tar.gzip",
                    "digest": layer,
                }
            ],
        }
        return self.manifest(repo, body, tags)

    def release(
        self,
        tags: tuple[str, ...],
        pins: dict[str, str],
        layer_type: str = guard.MT_RELEASE,
    ) -> str:
        text = (
            "release: "
            + tags[0]
            + "\nimages:\n"
            + "".join(f"  {k}: {v}\n" for k, v in pins.items())
        )
        body = {
            "schemaVersion": 2,
            "mediaType": MT_OCI_IMAGE,
            "config": {
                "mediaType": "application/vnd.oci.empty.v1+json",
                "digest": self.blob(b"{}"),
            },
            "layers": [{"mediaType": layer_type, "digest": self.blob(text.encode())}],
        }
        return self.manifest("krikz/rob_box/release", body, tags)


def run_guard(storage: Storage, channels=("dev", "test", "stable")):
    return guard.check(storage.v2, "krikz/rob_box/release", list(channels))


@pytest.fixture
def storage(tmp_path):
    return Storage(tmp_path / "data")


def test_previous_versions_of_a_floating_tag_may_go(storage):
    storage.image("krikz/rob_box", "svc v1")
    storage.image(
        "krikz/rob_box", "svc v2", ("svc-humble-dev", "svc-humble-dev-bbbbbbb")
    )
    code, lines = run_guard(storage)
    assert code == guard.SAFE, lines
    assert "  krikz/rob_box: живых манифестов 2, под тегами 1, без тегов 1" in lines
    assert lines[-1] == "ИТОГ: можно с --delete-untagged"


def test_child_manifest_of_a_tagged_index_blocks(storage):
    child = storage.image("krikz/rob_box", "svc arm64")
    storage.manifest(
        "krikz/rob_box",
        {
            "schemaVersion": 2,
            "mediaType": MT_OCI_INDEX,
            "manifests": [{"mediaType": MT_OCI_IMAGE, "digest": child}],
        },
        ("svc-multi",),
    )
    code, lines = run_guard(storage)
    assert code == guard.UNSAFE, lines
    assert any(
        "дочерний манифест" in line and "svc-multi" in line for line in lines
    ), lines


def test_build_cache_index_children_are_layers_not_manifests(storage):
    layer = storage.blob(b"cache layer")
    storage.manifest(
        "krikz/rob_box",
        {
            "schemaVersion": 2,
            "mediaType": MT_OCI_INDEX,
            "manifests": [
                {
                    "mediaType": "application/vnd.oci.image.layer.v1.tar+gzip",
                    "digest": layer,
                }
            ],
        },
        ("svc-buildcache",),
    )
    code, lines = run_guard(storage)
    assert code == guard.SAFE, lines


def test_image_of_the_channel_release_without_a_tag_blocks(storage):
    old = storage.image("krikz/rob_box", "svc v1")
    storage.image("krikz/rob_box", "svc v2", ("svc-humble-dev",))
    storage.release(("dev-aaaaaaa-1", "dev"), {"svc": LOCAL + "krikz/rob_box@" + old})
    code, lines = run_guard(storage)
    assert code == guard.UNSAFE, lines
    assert any(
        line.startswith("  - канал dev: образ krikz/rob_box@") for line in lines
    ), lines


def test_a_whole_old_release_is_protected_too(storage):
    old = storage.image("krikz/rob_box", "svc v1")
    new = storage.image("krikz/rob_box", "svc v2", ("svc-humble-dev",))
    storage.release(
        ("dev-aaaaaaa-1",),
        {
            "svc": LOCAL + "krikz/rob_box@" + old,
            "other": LOCAL + "krikz/rob_box@" + new,
        },
    )
    code, lines = run_guard(storage)
    assert code == guard.UNSAFE, lines
    assert any("релиз dev-aaaaaaa-1" in line for line in lines), lines


def test_an_old_release_already_missing_images_is_not_protected(storage):
    old = storage.image("krikz/rob_box", "svc v1")
    storage.image("krikz/rob_box", "svc v2", ("svc-humble-dev",))
    gone = "sha256:" + "0" * 64
    storage.release(
        ("dev-aaaaaaa-1",),
        {
            "svc": LOCAL + "krikz/rob_box@" + old,
            "other": LOCAL + "krikz/rob_box@" + gone,
        },
    )
    code, lines = run_guard(storage)
    assert code == guard.SAFE, lines
    assert any("скачиваются целиком: 0" in line for line in lines), lines


def test_untagged_copy_in_another_repository_does_not_block(storage):
    image = storage.image("krikz/rob_box", "rtabmap", ("rtabmap-humble-dev-ccccccc",))
    storage.revision("krikz/rob_box_base", image)
    storage.release(
        ("dev-ccccccc-1", "dev"), {"rtabmap": LOCAL + "krikz/rob_box@" + image}
    )
    code, lines = run_guard(storage)
    assert code == guard.SAFE, lines
    assert (
        "  krikz/rob_box_base: живых манифестов 1, под тегами 0, без тегов 1" in lines
    )


def test_external_images_in_a_release_are_ignored(storage):
    storage.release(
        ("dev-ddddddd-1", "dev"),
        {"cadvisor": "gcr.io/cadvisor/cadvisor:v0.52.1@sha256:" + "1" * 64},
    )
    code, lines = run_guard(storage)
    assert code == guard.SAFE, lines


def test_unreadable_channel_release_blocks(storage):
    storage.release(("dev",), {}, layer_type="application/octet-stream")
    code, lines = run_guard(storage)
    assert code == guard.UNSAFE, lines
    assert any("канала dev не прочитан" in line for line in lines), lines


def run_guard_as_cleanup_does(storage: Storage, monkeypatch, capsys, channels=None):
    """Сторож так, как его зовёт cleanup_registry.sh: список указателей — из окружения или умолчание."""
    monkeypatch.delenv("RELEASE_REPO", raising=False)
    if channels is None:
        monkeypatch.delenv("RELEASE_CHANNELS", raising=False)
    else:
        monkeypatch.setenv("RELEASE_CHANNELS", channels)
    code = guard.main([str(storage.v2)])
    return code, capsys.readouterr().out.splitlines()


def release_missing_an_image_under(storage: Storage, pointer: str) -> None:
    """Релиз под указателем: один образ остался без тега, второго в реестре уже нет."""
    old = storage.image("krikz/rob_box", "svc v1")
    storage.image("krikz/rob_box", "svc v2", ("svc-humble-dev",))
    gone = "sha256:" + "0" * 64
    storage.release(
        ("dev-aaaaaaa-1", pointer),
        {
            "svc": LOCAL + "krikz/rob_box@" + old,
            "other": LOCAL + "krikz/rob_box@" + gone,
        },
    )


@pytest.mark.parametrize("pointer", ["rollback", "humble-final"])
def test_hand_set_pointer_holds_what_is_left_of_its_release(
    storage, monkeypatch, capsys, pointer
):
    # #6302: как «просто релиз» такой набор не защищён (тест выше), и --delete-untagged унёс бы остаток точки
    # возврата. Под ручным указателем остаток держится так же, как под каналом сборки.
    release_missing_an_image_under(storage, pointer)
    code, lines = run_guard_as_cleanup_does(storage, monkeypatch, capsys)
    assert code == guard.UNSAFE, lines
    assert any(
        line.startswith(f"  - канал {pointer}: образ krikz/rob_box@") for line in lines
    ), lines
    assert any(
        f"указатели каналов: {pointer}; скачиваются целиком: 0" in line
        for line in lines
    ), lines


@pytest.mark.parametrize("pointer", ["rollback", "humble-final"])
def test_unreadable_release_under_a_hand_set_pointer_blocks(
    storage, monkeypatch, capsys, pointer
):
    storage.release((pointer,), {}, layer_type="application/octet-stream")
    code, lines = run_guard_as_cleanup_does(storage, monkeypatch, capsys)
    assert code == guard.UNSAFE, lines
    assert any(f"канала {pointer} не прочитан" in line for line in lines), lines


def test_release_channels_from_the_environment_replace_the_default(
    storage, monkeypatch, capsys
):
    release_missing_an_image_under(storage, "rollback")
    code, lines = run_guard_as_cleanup_does(
        storage, monkeypatch, capsys, channels="dev"
    )
    assert code == guard.SAFE, lines
    assert any("указатели каналов: нет" in line for line in lines), lines


def test_default_pointers_are_the_same_in_the_guard_the_tag_cleanup_and_release_py():
    """Указатель, который можно поставить, держат оба: уборка тегов и сторож сборки мусора (#6302)."""
    sys.path.insert(0, str(ROOT / "host" / "chuangong"))
    spec = importlib.util.spec_from_file_location(
        "release_for_gc_guard", ROOT / "scripts" / "build" / "release.py"
    )
    release_py = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(release_py)
    expected = list(release_py.BUILD_CHANNELS + release_py.HELD_POINTERS)
    assert guard.DEFAULT_CHANNELS.split() == expected

    found = [
        line
        for line in SCRIPT.read_text(encoding="utf-8").splitlines()
        if line.startswith("RELEASE_CHANNELS = os.environ.get(")
    ]
    assert len(found) == 1, found
    cleanup_default = found[0].split('"RELEASE_CHANNELS", "', 1)[1].split('"', 1)[0]
    assert cleanup_default == guard.DEFAULT_CHANNELS


def test_missing_storage(tmp_path):
    code, lines = guard.check(tmp_path / "nothing", "krikz/rob_box/release", ["dev"])
    assert code == guard.UNREADABLE, lines


# ------------------------------------------------------------------ cleanup_registry.sh, блок сборки мусора

BASH = shutil.which("bash")
CURL = shutil.which("curl")

DOCKER_SHIM = r"""import json, os, sys
args = sys.argv[1:]
with open(os.environ["FAKE_DOCKER_CALLS"], "a", encoding="utf-8") as calls:
    calls.write(json.dumps(args) + "\n")
if args[:1] == ["inspect"]:
    if args[-1] != os.environ["FAKE_CONTAINER"]:
        sys.exit(1)
    if "-f" in args:
        template = args[args.index("-f") + 1]
        print("registry:2.8.3" if "Config.Image" in template else os.environ["FAKE_DATA_DIR"])
    sys.exit(0)
if args[:1] == ["logs"]:
    path = os.environ.get("FAKE_DOCKER_LOGS", "")
    if path and os.path.exists(path):
        sys.stdout.write(open(path, encoding="utf-8").read())
        if os.environ.get("FAKE_DOCKER_LOGS_ONCE"):
            open(path, "w", encoding="utf-8").close()
    sys.exit(0)
if args[:1] == ["run"]:
    print("manifest eligible for deletion: sha256:" + "a" * 64)
    print("blob eligible for deletion: sha256:" + "b" * 64)
    print("blob eligible for deletion: sha256:" + "c" * 64)
sys.exit(0)
"""

JQ_SHIM = """import json, sys
data = json.load(sys.stdin)
for value in data[sys.argv[-1].strip(".[]")]:
    print(value)
"""


class OneRepoRegistry:
    """Реестр с одним репозиторием и одним плавающим тегом: удалять нечего, дело доходит до сборки мусора."""

    def __init__(self):
        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                bodies = {
                    "/v2/": {},
                    "/v2/_catalog": {"repositories": ["krikz/rob_box"]},
                    "/v2/krikz/rob_box/tags/list": {"tags": ["svc-humble-dev"]},
                }
                body = json.dumps(bodies.get(self.path, {})).encode()
                self.send_response(200 if self.path in bodies else 404)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            do_HEAD = do_GET

        self.server = HTTPServer(("127.0.0.1", 0), Handler)
        self.url = f"http://127.0.0.1:{self.server.server_port}"
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self):
        self.server.shutdown()


def shim(directory: Path, name: str, source: str) -> None:
    python = Path(sys.executable).as_posix()
    (directory / f"{name}.py").write_text(source, encoding="utf-8", newline="\n")
    wrapper = directory / name
    wrapper.write_text(
        f"#!/bin/sh\nexec '{python}' '{(directory / name).as_posix()}.py' \"$@\"\n",
        encoding="utf-8",
        newline="\n",
    )
    wrapper.chmod(wrapper.stat().st_mode | stat.S_IEXEC)


def run_cleanup(tmp_path: Path, storage: Storage, logs: str = "", **extra_env):
    shims = tmp_path / "bin"
    shims.mkdir()
    shim(shims, "docker", DOCKER_SHIM)
    if shutil.which("jq") is None:
        shim(shims, "jq", JQ_SHIM)
    if os.name == "nt" or shutil.which("python3") is None:
        python3 = shims / "python3"
        python3.write_text(
            f"#!/bin/sh\nexec '{Path(sys.executable).as_posix()}' \"$@\"\n",
            encoding="utf-8",
            newline="\n",
        )
        python3.chmod(python3.stat().st_mode | stat.S_IEXEC)
    calls = tmp_path / "docker-calls.jsonl"
    logs_file = tmp_path / "registry.log"
    logs_file.write_text(logs, encoding="utf-8")
    registry = OneRepoRegistry()
    env = dict(os.environ)
    env.update(
        {
            "PATH": shims.as_posix() + os.pathsep + env["PATH"],
            "REGISTRY_URL": registry.url,
            "REGISTRY_CONTAINER": "fake-registry",
            "FAKE_CONTAINER": "fake-registry",
            "FAKE_DATA_DIR": storage.root.as_posix(),
            "FAKE_DOCKER_CALLS": calls.as_posix(),
            "FAKE_DOCKER_LOGS": logs_file.as_posix(),
            "GC_LOG": (tmp_path / "gc.log").as_posix(),
            "PYTHONIOENCODING": "utf-8",
        }
    )
    env.update(extra_env)
    try:
        result = subprocess.run(
            [BASH, SCRIPT.as_posix(), "--keep", "5"],
            env=env,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=120,
        )
    finally:
        registry.close()
    recorded = (
        [json.loads(line) for line in calls.read_text(encoding="utf-8").splitlines()]
        if calls.exists()
        else []
    )
    return (
        result,
        [call[0] for call in recorded if call[0] in ("stop", "run", "start")],
        recorded,
    )


needs_shell = pytest.mark.skipif(
    BASH is None or CURL is None or os.name == "nt",
    reason="нужны bash, curl и df с --output",
)


@needs_shell
def test_gc_stops_the_registry_and_runs_with_delete_untagged(tmp_path, storage):
    storage.image("krikz/rob_box", "svc v1")
    storage.image("krikz/rob_box", "svc v2", ("svc-humble-dev",))
    result, order, recorded = run_cleanup(tmp_path, storage)
    out = result.stdout + result.stderr
    assert result.returncode == 0, out
    assert order == ["stop", "run", "start"], out
    run = next(call for call in recorded if call[0] == "run")
    assert run[1:4] == ["--rm", "--volumes-from", "fake-registry"], run
    assert run[5:] == [
        "garbage-collect",
        "--delete-untagged",
        "/etc/docker/registry/config.yml",
    ], run
    assert "удалено манифестов: 1, блобов: 2" in out, out
    assert "реестр снова отвечает" in out, out


PUT_LINE = '127.0.0.1 - - [16/Dec/2026:01:18:07 +0000] "PUT /v2/krikz/rob_box/manifests/x HTTP/1.1" 201 0\n'


@needs_shell
def test_gc_is_skipped_while_the_registry_is_being_written(tmp_path, storage):
    result, order, _ = run_cleanup(tmp_path, storage, logs=PUT_LINE, GC_WAIT_MINUTES="0")
    out = result.stdout + result.stderr
    assert result.returncode == 0, out
    assert order == [], out
    assert "сборку мусора пропускаю до следующего запуска" in out, out


@needs_shell
def test_gc_waits_for_the_registry_to_go_quiet(tmp_path, storage):
    """18.12.2026: в 04:00 МСК шла заливка — сборка мусора пропала на сутки. Теперь она ждёт тишины."""
    storage.image("krikz/rob_box", "svc v1")
    result, order, recorded = run_cleanup(
        tmp_path, storage, logs=PUT_LINE, FAKE_DOCKER_LOGS_ONCE="1", GC_RETRY_SECONDS="0"
    )
    out = result.stdout + result.stderr
    assert result.returncode == 0, out
    assert order == ["stop", "run", "start"], out
    assert "жду тишины (прошло 0 из 60 мин)" in out, out
    assert [call[0] for call in recorded].count("logs") == 2, out


@needs_shell
def test_gc_gives_up_when_the_registry_stays_busy(tmp_path, storage):
    result, order, recorded = run_cleanup(
        tmp_path, storage, logs=PUT_LINE, GC_WAIT_MINUTES="20", GC_RETRY_SECONDS="0"
    )
    out = result.stdout + result.stderr
    assert result.returncode == 0, out
    assert order == [], out
    assert "тишины за 20 мин не было" in out, out
    assert [call[0] for call in recorded].count("logs") == 3, out


@needs_shell
def test_gc_without_delete_untagged_when_the_guard_refuses(tmp_path, storage):
    old = storage.image("krikz/rob_box", "svc v1")
    storage.image("krikz/rob_box", "svc v2", ("svc-humble-dev",))
    storage.release(("dev-aaaaaaa-1", "dev"), {"svc": LOCAL + "krikz/rob_box@" + old})
    result, order, recorded = run_cleanup(tmp_path, storage)
    out = result.stdout + result.stderr
    assert result.returncode == 0, out
    assert order == ["stop", "run", "start"], out
    run = next(call for call in recorded if call[0] == "run")
    assert "--delete-untagged" not in run, run
    assert "--delete-untagged не включаю" in out, out


@needs_shell
def test_delete_untagged_can_be_switched_off(tmp_path, storage):
    storage.image("krikz/rob_box", "svc v1")
    result, order, recorded = run_cleanup(tmp_path, storage, GC_DELETE_UNTAGGED="never")
    assert result.returncode == 0, result.stdout + result.stderr
    run = next(call for call in recorded if call[0] == "run")
    assert "--delete-untagged" not in run, run
