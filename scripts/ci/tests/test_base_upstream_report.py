"""scripts/ci/base_upstream_report.py — строка в итог job'а базы: отстала ли база от upstream.

С #6657 база с неизменёнными входами не пересобирается и новый upstream сама не
подхватывает. Строка показывает отставание без автосборки. Docker Hub и реестр
здесь подставные: `_imagetools` подменён, реестр — фейк в памяти.
"""

from __future__ import annotations

import hashlib
import importlib.util
import json
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "host" / "chuangong"))

from chuangong.registry import Registry, Response  # noqa: E402

_SPEC = importlib.util.spec_from_file_location(
    "base_upstream_report_under_test", REPO_ROOT / "scripts" / "ci" / "base_upstream_report.py"
)
assert _SPEC is not None and _SPEC.loader is not None
report_py = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(report_py)  # type: ignore[union-attr]

BASE = REPO_ROOT / "docker" / "base"
LOCAL = "localhost:5000/krikz/rob_box_base"
OWN = [f"{LOCAL}:", "ghcr.io/krikz/rob_box_base:"]
UPSTREAM_LAYERS = [f"sha256:{'a' * 63}{i}" for i in range(3)]
OUR_EXTRA = [f"sha256:{'b' * 63}{i}" for i in range(2)]
INDEX = "sha256:" + "1" * 64
ARM64 = "sha256:" + "2" * 64


def _dockerfile(name: str) -> str:
    return (BASE / f"Dockerfile.{name}").read_text(encoding="utf-8")


# --- FROM последней стадии -------------------------------------------------


def test_from_of_the_real_bases():
    pcl_args = {"BASE_IMAGE": f"{LOCAL}:ros2-zenoh-lyrical-latest", "APT_PROXY": "http://x:3142"}
    assert report_py.final_from(_dockerfile("ros2-zenoh"), {}) == "ros:lyrical-ros-base"
    assert report_py.final_from(_dockerfile("depthai"), {}) == "ros:lyrical-ros-base"
    assert report_py.final_from(_dockerfile("rtabmap"), {}).startswith("introlab3it/rtabmap_ros:lyrical-latest@sha256:")
    assert report_py.final_from(_dockerfile("pcl"), pcl_args) == f"{LOCAL}:ros2-zenoh-lyrical-latest"
    assert report_py.final_from(_dockerfile("pcl"), {}) == "ghcr.io/krikz/rob_box_base:ros2-zenoh"


@pytest.mark.parametrize(
    ("dockerfile", "args", "expected"),
    [
        ("ARG D=humble\nFROM ros:${D}-ros-base AS build\nFROM build\n", {}, "ros:humble-ros-base"),
        ("ARG D\nFROM --platform=$BUILDPLATFORM ros:${D:-jazzy}-core\n", {}, "ros:jazzy-core"),
        ("ARG D=humble\nFROM ros:$D\n", {"D": "lyrical"}, "ros:lyrical"),
        ("FROM ros:lyrical\nARG D=x\n", {}, "ros:lyrical"),
    ],
)
def test_from_substitution(dockerfile, args, expected):
    assert report_py.final_from(dockerfile, args) == expected


def test_dockerfile_without_from_is_an_error():
    with pytest.raises(report_py.ReportError):
        report_py.final_from("ARG X=1\n", {})


# --- строка справки --------------------------------------------------------


class FakeRegistry:
    """Реестр с одним образом базы: манифест → config с diff_ids."""

    def __init__(self, diff_ids: list[str]) -> None:
        self.config = json.dumps({"rootfs": {"type": "layers", "diff_ids": diff_ids}}).encode()
        config_digest = "sha256:" + hashlib.sha256(self.config).hexdigest()
        self.config_digest = config_digest
        self.manifest = json.dumps({"schemaVersion": 2, "config": {"digest": config_digest}}).encode()

    def open(self, method, url, headers, data):
        if "/manifests/" in url:
            return Response(200, {}, self.manifest)
        if url.endswith(f"/blobs/{self.config_digest}"):
            return Response(200, {}, self.config)
        return Response(404, {}, b"")


def _fake_imagetools(calls, *, upstream_layers=UPSTREAM_LAYERS, index=INDEX, fail=None):
    def fake(ref, template):
        calls.append((ref, template))
        if fail:
            raise report_py.ReportError(fail)
        if template == "{{json .Manifest}}":
            return {
                "digest": index,
                "manifests": [
                    {"digest": "sha256:" + "3" * 64, "platform": {"os": "linux", "architecture": "amd64"}},
                    {"digest": ARM64, "platform": {"os": "linux", "architecture": "arm64", "variant": "v8"}},
                ],
            }
        assert template == "{{json .Image}}" and ref == f"ros@{ARM64}", ref
        return {"created": "2026-12-02T06:22:50Z", "rootfs": {"diff_ids": upstream_layers}}

    return fake


def _report(monkeypatch, dockerfile, ours, calls, build_args=None, **fake):
    monkeypatch.setattr(report_py, "_imagetools", _fake_imagetools(calls, **fake))
    registry = Registry("http://localhost:5000", FakeRegistry(ours))
    return report_py.report(
        "ros2-zenoh",
        dockerfile,
        f"{LOCAL}:ros2-zenoh-lyrical-in-0123456789ab",
        build_args or {},
        "linux/arm64",
        registry,
        OWN,
    )


def test_base_built_on_the_current_upstream(monkeypatch):
    calls = []
    line = _report(monkeypatch, _dockerfile("ros2-zenoh"), UPSTREAM_LAYERS + OUR_EXTRA, calls)
    assert line == (
        f"ros2-zenoh: upstream `ros:lyrical-ros-base` сейчас `{INDEX}` (linux/arm64 от 2026-12-02); "
        "база собрана на нём"
    )
    assert calls == [("ros:lyrical-ros-base", "{{json .Manifest}}"), (f"ros@{ARM64}", "{{json .Image}}")]


def test_base_behind_the_upstream(monkeypatch):
    old = [f"sha256:{'c' * 63}{i}" for i in range(3)]
    line = _report(monkeypatch, _dockerfile("ros2-zenoh"), old + OUR_EXTRA, [])
    assert line.endswith("база собрана на более старом — обновить: force_rebuild или правка входов базы")


def test_pinned_from_reports_whether_the_tag_moved(monkeypatch):
    pinned = "FROM introlab3it/rtabmap_ros:lyrical-latest@" + INDEX + "\n"
    same = _report(monkeypatch, pinned, [], [])
    assert same.endswith("тег `introlab3it/rtabmap_ros:lyrical-latest` смотрит туда же")
    child = _report(monkeypatch, pinned.replace(INDEX, ARM64), [], [])
    assert child.endswith("смотрит туда же")
    moved = _report(monkeypatch, pinned, [], [], index="sha256:" + "9" * 64)
    assert "сдвинулся — сейчас `sha256:" + "9" * 64 + "`" in moved


def test_own_base_needs_no_upstream_lookup(monkeypatch):
    calls = []
    line = _report(
        monkeypatch,
        _dockerfile("pcl"),
        [],
        calls,
        build_args={"BASE_IMAGE": f"{LOCAL}:ros2-zenoh-lyrical-latest"},
    )
    assert line == f"ros2-zenoh: FROM своей базы `{LOCAL}:ros2-zenoh-lyrical-latest` — сверка upstream не нужна"
    assert calls == []


def test_docker_hub_failure_is_a_line_not_an_error(monkeypatch):
    line = _report(monkeypatch, _dockerfile("ros2-zenoh"), [], [], fail="429 Too Many Requests")
    assert line == "ros2-zenoh: upstream `ros:lyrical-ros-base` не прочитан (429 Too Many Requests) — справка пропущена"


def test_main_appends_to_the_summary_and_never_fails(monkeypatch, tmp_path, capsys):
    monkeypatch.setattr(report_py, "_imagetools", _fake_imagetools([], fail="нет сети"))
    summary = tmp_path / "summary.md"
    summary.write_text("# итог\n", encoding="utf-8")
    code = report_py.main(
        [
            "--name", "depthai",
            "--dockerfile", str(BASE / "Dockerfile.depthai"),
            "--image", f"{LOCAL}:depthai-lyrical-in-0123456789ab",
            "--build-args", "APT_PROXY=http://host.docker.internal:3142",
            "--summary", str(summary),
        ]
    )
    assert code == 0
    line = "depthai: upstream `ros:lyrical-ros-base` не прочитан (нет сети) — справка пропущена"
    assert capsys.readouterr().out.strip() == line
    assert summary.read_text(encoding="utf-8") == f"# итог\n- {line}\n"


def test_main_missing_dockerfile_is_a_line_too(tmp_path, capsys):
    code = report_py.main(
        ["--dockerfile", str(tmp_path / "nope"), "--image", f"{LOCAL}:pcl-lyrical-in-0123456789ab"]
    )
    assert code == 0
    assert capsys.readouterr().out.startswith("pcl-lyrical: справка об upstream не составлена")
