"""Страж набора образов: одна версия rmw_zenoh во всех образах робота и связанная библиотека (#6302).

Образ службы собирается сам по себе и делает `dist-upgrade`. На Lyrical rmw_zenoh ставится из apt: образы разных
дней могли бы получить разные версии, а узлы с разным rmw_zenoh друг друга не слышат — молча.

``scripts/ci/check_rmw_zenoh_set.py`` идёт настоящий, ``docker`` подставной: он отдаёт архив с
``/var/lib/dpkg/status`` образа и вывод ``ldd -r``. Манифест сборки настоящий — по нему тест знает состав набора.
"""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "scripts" / "ci" / "check_rmw_zenoh_set.py"
MANIFEST = yaml.safe_load((ROOT / "docker" / "build-manifest.yaml").read_text(encoding="utf-8"))
PREFIX = "registry.invalid/krikz/rob_box"
pytestmark = pytest.mark.skipif(os.name != "posix", reason="подставной docker — исполняемый файл POSIX")

# Подставной docker. Каталог $FAKE/<ключ образа>/: status — текст dpkg status, ldd — вывод ldd -r,
# absent — образа нет локально, ldd_rc — код возврата ldd.
FAKE_DOCKER = r"""#!/usr/bin/env python3
import io, os, sys, tarfile
from pathlib import Path

fake = Path(os.environ["FAKE"])
args = sys.argv[1:]
with (fake / "calls").open("a", encoding="utf-8") as log:
    log.write(" ".join(args) + "\n")

def state(image):
    return fake / image.replace("/", "_").replace(":", "_")

if args[:2] == ["image", "inspect"]:
    sys.exit(1 if (state(args[2]) / "absent").exists() or not state(args[2]).exists() else 0)
if args[0] == "pull":
    target = state(args[-1])
    if not target.exists():
        sys.stderr.write("manifest unknown\n")
        sys.exit(1)
    (target / "absent").unlink(missing_ok=True)
    sys.exit(0)
if args[0] == "create":
    print("container-of-" + args[-1])
    sys.exit(0)
if args[0] == "cp":
    image = args[1].split(":/var/lib/dpkg/status")[0].removeprefix("container-of-")
    status = state(image) / "status"
    if not status.exists():
        sys.stderr.write("Could not find the file /var/lib/dpkg/status in container\n")
        sys.exit(1)
    data = status.read_bytes()
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode="w") as archive:
        info = tarfile.TarInfo("status")
        info.size = len(data)
        archive.addfile(info, io.BytesIO(data))
    sys.stdout.buffer.write(buffer.getvalue())
    sys.exit(0)
if args[0] == "run":
    image = next(arg for arg in args if arg.startswith(os.environ["PREFIX"]) or arg.startswith("extra/"))
    target = state(image)
    sys.stdout.write((target / "ldd").read_text(encoding="utf-8") if (target / "ldd").exists() else "")
    sys.exit(int((target / "ldd_rc").read_text()) if (target / "ldd_rc").exists() else 0)
sys.exit(0)
"""

LDD_OK = """\tlinux-vdso.so.1 (0x0000ffff8a2f0000)
\tlibzenohc.so => /opt/ros/lyrical/lib/libzenohc.so (0x0000ffff89000000)
\tlibrcutils.so => /opt/ros/lyrical/lib/librcutils.so (0x0000ffff88fc0000)
\tlibc.so.6 => /lib/aarch64-linux-gnu/libc.so.6 (0x0000ffff88e00000)
"""


def _status(distro: str, version: str | None, vendor: str = "0.10.9-1resolute.20261210.224737") -> str:
    stanzas = ["Package: bash\nStatus: install ok installed\nVersion: 5.3-1\nDescription: shell\n continued line"]
    if version:
        stanzas.append(f"Package: ros-{distro}-rmw-zenoh-cpp\nStatus: install ok installed\nVersion: {version}")
        stanzas.append(f"Package: ros-{distro}-zenoh-cpp-vendor\nStatus: install ok installed\nVersion: {vendor}")
    stanzas.append("Package: ros-old-rmw\nStatus: deinstall ok config-files\nVersion: 0.0.1")
    return "\n\n".join(stanzas) + "\n"


def _set_images(distro: str, image_tag: str, docker_tag: str) -> list[str]:
    """Состав набора по манифесту — тем же правилом, что деплой: тег сборки у служб с пином, тег канала у остальных."""
    images = []
    for pi in MANIFEST["pis"].values():
        for name, spec in pi["services"].items():
            if spec.get("site_only"):
                continue
            tag = image_tag if spec.get("image_versions", False) is not False else docker_tag
            with_distro = (spec.get("tag") or {}).get("ros_distro", True)
            images.append(f"{PREFIX}:{name}-{distro}-{tag}" if with_distro else f"{PREFIX}:{name}-{tag}")
    return images


class Registry:
    def __init__(self, root: Path, distro: str = "lyrical"):
        self.fake = root / "fake"
        self.fake.mkdir()
        self.distro = distro
        self.bin = root / "bin"
        self.bin.mkdir()
        (self.bin / "docker").write_text(FAKE_DOCKER, encoding="utf-8", newline="\n")
        (self.bin / "docker").chmod(0o755)
        self.images = _set_images(distro, "test-39ad7da", "test")
        for image in self.images:
            ros = "supercollider" not in image
            self.image(image, "0.10.9-1resolute.20261210.231843" if ros else None)

    def image(self, image: str, version: str | None, ldd: str = LDD_OK) -> Path:
        target = self.fake / image.replace("/", "_").replace(":", "_")
        target.mkdir(exist_ok=True)
        (target / "status").write_text(_status(self.distro, version), encoding="utf-8", newline="\n")
        (target / "ldd").write_text(ldd, encoding="utf-8", newline="\n")
        return target

    def named(self, service: str) -> str:
        found = [image for image in self.images if f":{service}-" in image]
        assert len(found) == 1, found
        return found[0]

    def calls(self) -> list[str]:
        path = self.fake / "calls"
        return path.read_text(encoding="utf-8").splitlines() if path.exists() else []

    def run(self, *extra: str) -> subprocess.CompletedProcess:
        env = {
            **os.environ,
            "PATH": f"{self.bin}{os.pathsep}{os.environ.get('PATH', '/usr/bin:/bin')}",
            "FAKE": str(self.fake),
            "PREFIX": PREFIX,
            "PYTHONIOENCODING": "utf-8",
        }
        env.pop("GITHUB_STEP_SUMMARY", None)
        arguments = ["--docker-tag", "test", "--image-tag", "test-39ad7da", "--prefix", PREFIX]
        arguments += ["--ros-distro", self.distro, *extra]
        return _script(arguments, env)


def _script(arguments: list[str], env: dict[str, str]) -> subprocess.CompletedProcess:
    return subprocess.run(
        [sys.executable, str(SCRIPT), *arguments],
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=120,
    )


@pytest.fixture()
def registry(tmp_path):
    return Registry(tmp_path)


def test_a_set_built_at_once_passes(registry):
    done = registry.run()

    assert done.returncode == 0, done.stdout + done.stderr
    with_ros = len(registry.images) - 1
    assert f"Набор согласован: rmw_zenoh 0.10.9 в {with_ros} образах." in done.stdout
    assert "supercollider-test` | пакета нет — в сравнение не идёт" in done.stdout
    assert done.stdout.count("| чисто |") == with_ros


def test_the_set_is_every_robot_service_of_the_manifest(registry):
    """Консоль площадки (site_only) образ роботу не ставит; базовый voice-base идёт под тегом канала."""
    registry.run()

    examined = [call.split()[-1] for call in registry.calls() if call.startswith("create ")]
    assert examined == registry.images
    assert not [image for image in examined if ":quest-" in image]
    assert f"{PREFIX}:voice-base-lyrical-test" in examined
    assert f"{PREFIX}:nav2-lyrical-test-39ad7da" in examined


def test_images_are_not_started_to_read_the_version(registry):
    """Версия читается из файла образа: `docker create` и `docker cp`, контейнер удаляется."""
    registry.run("--no-ldd")

    calls = registry.calls()
    assert not [call for call in calls if call.startswith("run ")]
    assert len([call for call in calls if call.startswith("rm -f container-of-")]) == len(registry.images)
    assert all("--platform linux/arm64" in call for call in calls if call.startswith("create "))


def test_another_upstream_version_fails_the_set_and_names_both_groups(registry):
    """Образ пересобран после синхронизации с новым rmw_zenoh: остальные его не услышат."""
    registry.image(registry.named("nav2"), "0.10.10-1resolute.20261224.101500")

    done = registry.run()

    assert done.returncode == 1, done.stdout + done.stderr
    assert "::error title=Набор образов: rmw_zenoh (#6302)::в наборе разные версии rmw_zenoh" in done.stdout
    assert f"0.10.10: {registry.named('nav2')}" in done.stdout
    assert "0.10.9: " in done.stdout and "Набор согласован" not in done.stdout


def test_a_rebuild_of_the_same_upstream_version_is_a_warning(registry):
    registry.image(registry.named("teleop"), "0.10.9-1resolute.20261224.101500")

    done = registry.run()

    assert done.returncode == 0, done.stdout + done.stderr
    assert "::warning title=Набор образов: rmw_zenoh (#6302)::версия автора одна" in done.stdout
    assert "пересборки синхронизации разные" in done.stdout
    assert "Набор собран не разом" in done.stdout


def test_an_unlinked_library_fails_the_set(registry):
    """Pin оставил прежний rmw_zenoh рядом с обновлённым ROS: библиотека не находит символ."""
    registry.image(
        registry.named("perception"),
        "0.10.9-1resolute.20261210.231843",
        LDD_OK + "undefined symbol: rmw_serialize\t(/opt/ros/lyrical/lib/librmw_zenoh_cpp.so)\n",
    )
    registry.image(
        registry.named("lslidar"),
        "0.10.9-1resolute.20261210.231843",
        LDD_OK + "\tlibrmw_dds_common.so => not found\n",
    )

    done = registry.run()

    assert done.returncode == 1, done.stdout + done.stderr
    perception, lslidar = registry.named("perception"), registry.named("lslidar")
    assert f"{perception}: librmw_zenoh_cpp.so не связана — undefined symbol: rmw_serialize" in done.stdout
    assert f"{lslidar}: librmw_zenoh_cpp.so не связана — librmw_dds_common.so => not found" in done.stdout
    assert done.stdout.count("не связана: 1") == 2


def test_ldd_that_did_not_run_is_not_a_clean_result(registry):
    """Нет эмулятора — ldd молчит. Пустой вывод не значит «неразрешённых символов нет»."""
    target = registry.image(registry.named("rtabmap"), "0.10.9-1resolute.20261210.231843", "exec format error\n")
    (target / "ldd_rc").write_text("126", encoding="utf-8")

    done = registry.run()

    assert done.returncode == 1, done.stdout + done.stderr
    assert "ldd -r не показал ни одной связанной библиотеки (код 126)" in done.stdout


def test_an_image_that_cannot_be_read_fails_the_set(registry):
    missing = registry.fake / registry.named("ros2-control").replace("/", "_").replace(":", "_")
    for path in missing.iterdir():
        path.unlink()
    missing.rmdir()

    done = registry.run()

    assert done.returncode == 1, done.stdout + done.stderr
    assert f"{registry.named('ros2-control')}: не проверен — образа нет локально, и скачать не вышло" in done.stdout


def test_an_image_missing_locally_is_pulled(registry):
    oak_d = registry.fake / registry.named("oak-d").replace("/", "_").replace(":", "_")
    (oak_d / "absent").write_text("", encoding="utf-8")

    done = registry.run()

    assert done.returncode == 0, done.stdout + done.stderr
    pulls = [call for call in registry.calls() if call.startswith("pull ")]
    assert pulls == [f"pull --quiet --platform linux/arm64 {registry.named('oak-d')}"]


def test_an_extra_image_joins_the_comparison(registry):
    """Консоль площадки говорит с роботом: её образ сверяется тем же правилом."""
    registry.image("extra/quest:lyrical-amd64", "0.10.10-1resolute.20261224.101500")

    done = registry.run("--image", "extra/quest:lyrical-amd64", "--no-ldd")

    assert done.returncode == 1, done.stdout + done.stderr
    assert "0.10.10: extra/quest:lyrical-amd64" in done.stdout


def test_a_set_without_the_package_is_a_wrong_call_not_a_pass(tmp_path):
    """Не тот дистрибутив в ключе: пакета с таким именем нет ни в одном образе."""
    registry = Registry(tmp_path, distro="humble")
    for image in registry.images:
        registry.image(image, None)

    done = registry.run()

    assert done.returncode == 1, done.stdout + done.stderr
    assert "ни в одном образе набора нет пакета rmw_zenoh" in done.stdout


def test_the_report_goes_to_the_step_summary(registry, tmp_path):
    summary = tmp_path / "summary.md"
    env = {
        **os.environ,
        "PATH": f"{registry.bin}{os.pathsep}{os.environ.get('PATH', '/usr/bin:/bin')}",
        "FAKE": str(registry.fake),
        "PREFIX": PREFIX,
        "GITHUB_STEP_SUMMARY": str(summary),
        "ROS_DISTRO": "lyrical",
    }
    arguments = ["--docker-tag", "test", "--image-tag", "test-39ad7da", "--prefix", PREFIX, "--no-ldd"]

    done = _script(arguments, env)

    assert done.returncode == 0, done.stdout + done.stderr
    text = summary.read_text(encoding="utf-8")
    assert text.startswith("### Набор образов: rmw_zenoh (lyrical, test-39ad7da)")
    assert "| `nav2-lyrical-test-39ad7da` | 0.10.9-1resolute.20261210.231843 |" in text
