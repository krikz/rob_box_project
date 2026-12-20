"""#3540: cleanup_registry.sh --keep не должен удалять манифест, на который
указывает плавающий тег (<svc>-humble-dev, *-local, score-library-*, ...).

Фейковый registry v2 (http.server в потоке) хранит теги -> digest и честно
исполняет DELETE по digest: снимает ВСЕ теги с этим digest, как настоящий.
"""

from __future__ import annotations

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

SCRIPT = Path(__file__).resolve().parents[3] / "docker/build/scripts/cleanup_registry.sh"
BASH = shutil.which("bash")

pytestmark = pytest.mark.skipif(
    BASH is None or shutil.which("curl") is None,
    reason="bash/curl not available",
)

JQ_SHIM = """import json, sys
# минимальный jq: -r '.repositories[]' / '.tags[]'
expr = sys.argv[-1]
data = json.load(sys.stdin)
for v in data[expr.strip(".[]")]:
    print(v)
"""


class FakeRegistry:
    def __init__(self, repos, raw=None, broken=()):
        # repos: {repo: {tag: (digest, created)}}
        # raw: {путь после /v2/: bytes} — ответ как есть (манифест и блоб релиза, #4375)
        # broken: пути после /v2/, на которые реестр отвечает 500
        self.repos = repos
        self.raw = raw or {}
        self.broken = set(broken)
        self.deleted = []
        outer = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, code, body=b"", headers=None):
                self.send_response(code)
                for k, v in (headers or {}).items():
                    self.send_header(k, v)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                if self.command != "HEAD":
                    self.wfile.write(body)

            def _route(self):
                parts = self.path.split("/")  # '', v2, ...
                if self.path == "/v2/":
                    return self._send(200, b"{}")
                if self.path == "/v2/_catalog":
                    return self._send(200, json.dumps({"repositories": list(outer.repos)}).encode())
                if self.path[len("/v2/") :] in outer.broken:
                    return self._send(500)
                if self.path[len("/v2/") :] in outer.raw:
                    return self._send(200, outer.raw[self.path[len("/v2/") :]])
                repo = "/".join(parts[2:-2])
                kind, ref = parts[-2], parts[-1]
                tags = outer.repos.get(repo, {})
                if kind == "tags":
                    return self._send(200, json.dumps({"tags": list(tags)}).encode())
                if kind == "manifests":
                    if self.command == "DELETE":
                        victims = [t for t, (d, _) in tags.items() if d == ref]
                        for t in victims:
                            del tags[t]
                        outer.deleted.append((repo, ref, victims))
                        return self._send(202)
                    if ref not in tags:
                        return self._send(404)
                    digest, _ = tags[ref]
                    body = json.dumps({"config": {"digest": "cfg-" + digest}}).encode()
                    return self._send(200, body, {"Docker-Content-Digest": digest})
                if kind == "blobs":
                    created = next((c for d, c in tags.values() if "cfg-" + d == ref), "")
                    return self._send(200, json.dumps({"created": created}).encode())
                return self._send(404)

            do_GET = do_HEAD = do_DELETE = _route

        self.srv = HTTPServer(("127.0.0.1", 0), H)
        self.url = f"http://127.0.0.1:{self.srv.server_port}"
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()

    def close(self):
        self.srv.shutdown()


def _run(reg, tmp_path, *args):
    shimdir = tmp_path / "bin"
    shimdir.mkdir()
    py = Path(sys.executable).as_posix()
    if shutil.which("jq") is None:
        jq = shimdir / "jq"
        jq_py = shimdir / "jq.py"
        jq_py.write_text(JQ_SHIM, encoding="utf-8", newline="\n")
        jq.write_text(
            f"#!/bin/sh\nexec '{py}' '{jq_py.as_posix()}' \"$@\"\n",
            encoding="utf-8",
            newline="\n",
        )
        jq.chmod(jq.stat().st_mode | stat.S_IEXEC)
    if os.name == "nt" or shutil.which("python3") is None:  # на Windows python3 — заглушка Store
        py3 = shimdir / "python3"
        py3.write_text(f"#!/bin/sh\nexec '{py}' \"$@\"\n", encoding="utf-8", newline="\n")
        py3.chmod(py3.stat().st_mode | stat.S_IEXEC)
    env = dict(os.environ)
    env["PATH"] = shimdir.as_posix() + os.pathsep + env["PATH"]
    env["REGISTRY_URL"] = reg.url
    env["REGISTRY_CONTAINER"] = "no-such-container"
    env["PYTHONIOENCODING"] = "utf-8"
    r = subprocess.run(
        [BASH, SCRIPT.as_posix(), *args],
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=120,
    )
    # защита от вакуумного PASS: скрипт обязан увидеть репозитории
    assert "No repositories found" not in r.stdout, r.stdout + r.stderr
    return r


def test_sha_tag_sharing_digest_with_floating_tag_is_skipped(tmp_path):
    # keep=2: aaaaaaa старый и делит digest с плавающным тегом (образ не менялся)
    # -> кандидат на удаление, но защищён; ddddddd реально старый -> удалён.
    reg = FakeRegistry(
        {
            "ceiling-camera": {
                "ceiling-camera-humble-dev": ("sha256:same", "2026-10-01T00:00:00Z"),
                "ceiling-camera-humble-dev-aaaaaaa": ("sha256:same", "2026-10-01T00:00:00Z"),
                "ceiling-camera-humble-dev-bbbbbbb": ("sha256:new", "2026-10-05T00:00:00Z"),
                "ceiling-camera-humble-dev-ccccccc": ("sha256:newer", "2026-10-06T00:00:00Z"),
                "ceiling-camera-humble-dev-ddddddd": ("sha256:old", "2026-09-01T00:00:00Z"),
            }
        }
    )
    try:
        r = _run(reg, tmp_path, "--keep", "2")
        out = r.stdout + r.stderr
        assert r.returncode == 0, out
        tags = reg.repos["ceiling-camera"]
        assert "ceiling-camera-humble-dev" in tags, out  # плавающий цел
        assert "ceiling-camera-humble-dev-aaaaaaa" in tags, out
        assert "ceiling-camera-humble-dev-ddddddd" not in tags, out
        assert "держит тег ceiling-camera-humble-dev" in out, out
        assert all(d != "sha256:same" for _, d, _ in reg.deleted)
    finally:
        reg.close()


def test_candidate_sharing_digest_with_kept_sha_tag_is_skipped(tmp_path):
    reg = FakeRegistry(
        {
            "svc": {
                "svc-humble-dev-1111111": ("sha256:x", "2026-10-01T00:00:00Z"),
                "svc-humble-dev-2222222": ("sha256:x", "2026-10-01T00:00:00Z"),
                "svc-humble-dev-3333333": ("sha256:y", "2026-10-03T00:00:00Z"),
            }
        }
    )
    try:
        r = _run(reg, tmp_path, "--keep", "2")
        assert r.returncode == 0, r.stdout + r.stderr
        assert len(reg.repos["svc"]) == 3, r.stdout + r.stderr
    finally:
        reg.close()


def test_dry_run_deletes_nothing(tmp_path):
    reg = FakeRegistry(
        {
            "s": {
                "s-dev-aaaaaaa": ("sha256:1", "2026-01-01T00:00:00Z"),
                "s-dev-bbbbbbb": ("sha256:2", "2026-02-01T00:00:00Z"),
            }
        }
    )
    try:
        r = _run(reg, tmp_path, "--keep", "1", "--dry-run")
        assert r.returncode == 0, r.stdout + r.stderr
        assert reg.deleted == []
    finally:
        reg.close()


# --- #4375: образ релиза под указателем канала чистка не удаляет ---------------------------------------------
#
# release.yaml называет образы по digest. Указатель канала двигает только полная сборка, а sha-теги сервиса
# плодит и сборка одного сервиса: после N таких сборок образ из релиза стал бы N+1-м по счёту.

RELEASE_REPO = "krikz/rob_box/release"
MT_RELEASE = "application/vnd.robbox.release.manifest.v1+yaml"
NAV2_IN_RELEASE = "sha256:" + "a1" * 32


def _channel_release(channel, release, digests):
    """Ответы реестра для указателя канала: манифест артефакта и release.yaml в блобе."""
    lines = [f"release: {release}", f"channel: {channel}", "roles:", "  main:", "    images:"]
    lines += [f"      svc{n}: 10.1.1.249:5000/krikz/rob_box@{d}" for n, d in enumerate(digests)]
    manifest = {"layers": [{"mediaType": MT_RELEASE, "digest": "sha256:" + "f0" * 32}]}
    return {
        f"{RELEASE_REPO}/manifests/{channel}": json.dumps(manifest).encode(),
        f"{RELEASE_REPO}/blobs/sha256:" + "f0" * 32: ("\n".join(lines) + "\n").encode(),
    }


def _nav2_after_three_single_service_builds():
    """Релиз канала собран на aaaaaaa; потом nav2 трижды пересобирали отдельно."""
    return {
        "krikz/rob_box": {
            "nav2-humble-dev-aaaaaaa": (NAV2_IN_RELEASE, "2026-12-01T00:00:00Z"),
            "nav2-humble-dev-bbbbbbb": ("sha256:" + "b2" * 32, "2026-12-02T00:00:00Z"),
            "nav2-humble-dev-ccccccc": ("sha256:" + "c3" * 32, "2026-12-03T00:00:00Z"),
            "nav2-humble-dev-ddddddd": ("sha256:" + "d4" * 32, "2026-12-04T00:00:00Z"),
        }
    }


def test_image_of_the_channel_release_survives_newer_single_service_builds(tmp_path):
    reg = FakeRegistry(
        _nav2_after_three_single_service_builds(),
        raw=_channel_release("dev", "dev-aaaaaaa-1429", [NAV2_IN_RELEASE]),
    )
    try:
        r = _run(reg, tmp_path, "--keep", "2")
        out = r.stdout + r.stderr
        assert r.returncode == 0, out
        tags = reg.repos["krikz/rob_box"]
        assert "nav2-humble-dev-aaaaaaa" in tags, "образ релиза канала удалён: релиз больше не скачать\n" + out
        assert "образ релиза канала dev → dev-aaaaaaa-1429" in out, out
        assert "nav2-humble-dev-bbbbbbb" not in tags, "обычная чистка должна работать: третий по свежести тег лишний"
        assert sorted(tags) == ["nav2-humble-dev-aaaaaaa", "nav2-humble-dev-ccccccc", "nav2-humble-dev-ddddddd"]
    finally:
        reg.close()


def test_without_a_channel_pointer_the_cleanup_works_as_before(tmp_path):
    """Реестр без релизов (404 на указатель): защищать нечего, лишние теги удаляются."""
    reg = FakeRegistry(_nav2_after_three_single_service_builds())
    try:
        r = _run(reg, tmp_path, "--keep", "2")
        assert r.returncode == 0, r.stdout + r.stderr
        assert sorted(reg.repos["krikz/rob_box"]) == ["nav2-humble-dev-ccccccc", "nav2-humble-dev-ddddddd"]
    finally:
        reg.close()


@pytest.mark.parametrize(
    "broken",
    [f"{RELEASE_REPO}/manifests/dev", f"{RELEASE_REPO}/blobs/sha256:" + "f0" * 32],
    ids=["указатель", "release.yaml"],
)
def test_unreadable_channel_release_means_nothing_is_deleted(tmp_path, broken):
    """Что защищать — неизвестно: реестр ответил ошибкой на указатель или на release.yaml."""
    reg = FakeRegistry(
        _nav2_after_three_single_service_builds(),
        raw=_channel_release("dev", "dev-aaaaaaa-1429", [NAV2_IN_RELEASE]),
        broken=[broken],
    )
    try:
        r = _run(reg, tmp_path, "--keep", "2")
        out = r.stdout + r.stderr
        assert r.returncode == 0, out
        assert len(reg.repos["krikz/rob_box"]) == 4, out
        assert reg.deleted == []
        assert "релиз под указателем канала не прочитан" in out
    finally:
        reg.close()


def test_every_channel_protects_its_own_release(tmp_path):
    """dev ушёл вперёд, stable стоит на старом релизе: образ stable не удаляется, хотя он самый старый."""
    raw = _channel_release("dev", "dev-ddddddd-1500", ["sha256:" + "d4" * 32])
    stable = _channel_release("stable", "2026.12.01-1", [NAV2_IN_RELEASE])
    # у каналов разные блобы release.yaml
    stable_blob = "sha256:" + "e5" * 32
    stable[f"{RELEASE_REPO}/manifests/stable"] = json.dumps(
        {"layers": [{"mediaType": MT_RELEASE, "digest": stable_blob}]}
    ).encode()
    stable[f"{RELEASE_REPO}/blobs/{stable_blob}"] = stable.pop(f"{RELEASE_REPO}/blobs/sha256:" + "f0" * 32)
    raw.update(stable)
    reg = FakeRegistry(_nav2_after_three_single_service_builds(), raw=raw)
    try:
        r = _run(reg, tmp_path, "--keep", "1")
        out = r.stdout + r.stderr
        assert r.returncode == 0, out
        assert sorted(reg.repos["krikz/rob_box"]) == ["nav2-humble-dev-aaaaaaa", "nav2-humble-dev-ddddddd"], out
        assert "образ релиза канала stable → 2026.12.01-1" in out
    finally:
        reg.close()


def test_the_rollback_pointer_protects_its_release_by_default(tmp_path):
    """#6302: канал dev ушёл вперёд, а робот перед сменой дистрибутива стоит на прежнем релизе.

    Его образ — самый старый в группе. Без указателя rollback он ушёл бы из реестра, и откат упал бы на Pull.
    """
    raw = _channel_release("dev", "dev-ddddddd-1500", ["sha256:" + "d4" * 32])
    held = _channel_release("rollback", "dev-aaaaaaa-1429", [NAV2_IN_RELEASE])
    held_blob = "sha256:" + "e5" * 32
    held[f"{RELEASE_REPO}/manifests/rollback"] = json.dumps(
        {"layers": [{"mediaType": MT_RELEASE, "digest": held_blob}]}
    ).encode()
    held[f"{RELEASE_REPO}/blobs/{held_blob}"] = held.pop(f"{RELEASE_REPO}/blobs/sha256:" + "f0" * 32)
    raw.update(held)
    reg = FakeRegistry(_nav2_after_three_single_service_builds(), raw=raw)
    try:
        r = _run(reg, tmp_path, "--keep", "1")
        out = r.stdout + r.stderr
        assert r.returncode == 0, out
        assert sorted(reg.repos["krikz/rob_box"]) == ["nav2-humble-dev-aaaaaaa", "nav2-humble-dev-ddddddd"], out
        assert "образ релиза канала rollback → dev-aaaaaaa-1429" in out
    finally:
        reg.close()


def test_default_channels_are_the_build_channels_and_the_hand_set_pointers():
    """Список в уборке и в release.py один: указатель, который можно поставить, уборка обязана держать."""
    import importlib.util  # noqa: PLC0415

    root = Path(__file__).resolve().parents[3]
    sys.path.insert(0, str(root / "host" / "chuangong"))
    spec = importlib.util.spec_from_file_location("release_for_pointers", root / "scripts" / "build" / "release.py")
    release_py = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(release_py)
    text = SCRIPT.read_text(encoding="utf-8")
    found = [line for line in text.splitlines() if line.startswith("RELEASE_CHANNELS = os.environ.get(")]
    assert len(found) == 1, found
    default = found[0].split('"RELEASE_CHANNELS", "', 1)[1].split('"', 1)[0].split()
    assert default == list(release_py.BUILD_CHANNELS + release_py.HELD_POINTERS)


def test_platform_sha_tags_are_kept_per_platform(tmp_path):
    # #5938: quest-humble-dev-<sha>-amd64 раньше считался плавающим и не чистился (43 тега на 16.12.2026).
    reg = FakeRegistry(
        {
            "quest": {
                "quest-humble-dev-aaaaaaa-amd64": ("sha256:a1", "2026-12-01T00:00:00Z"),
                "quest-humble-dev-bbbbbbb-amd64": ("sha256:a2", "2026-12-02T00:00:00Z"),
                "quest-humble-dev-ccccccc-amd64": ("sha256:a3", "2026-12-03T00:00:00Z"),
                "quest-humble-dev-aaaaaaa": ("sha256:r1", "2026-12-01T00:00:00Z"),
                "quest-humble-dev-bbbbbbb": ("sha256:r2", "2026-12-02T00:00:00Z"),
                "quest-buildcache-amd64": ("sha256:cache", "2026-12-03T00:00:00Z"),
            }
        }
    )
    try:
        r = _run(reg, tmp_path, "--keep", "2")
        out = r.stdout + r.stderr
        assert r.returncode == 0, out
        assert sorted(reg.repos["quest"]) == [
            "quest-buildcache-amd64",
            "quest-humble-dev-aaaaaaa",
            "quest-humble-dev-bbbbbbb",
            "quest-humble-dev-bbbbbbb-amd64",
            "quest-humble-dev-ccccccc-amd64",
        ], out
    finally:
        reg.close()
