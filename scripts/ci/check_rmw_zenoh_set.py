#!/usr/bin/env python3
"""Страж набора образов: во всех образах робота одна версия rmw_zenoh, и её библиотека связана (#6302).

Зачем. Образ службы собирается сам по себе и на старте делает `apt-get dist-upgrade`. На ROS 2 Lyrical rmw_zenoh
ставится из apt, а не из наших файлов: образы, собранные в разные дни, могли бы получить разные версии. Узлы с
разным rmw_zenoh друг друга не слышат или слышат не всё — молча, без ошибки в журнале. Базы закрепляют версию
(pin, #6446), но pin оставляет прежний rmw_zenoh рядом с обновлённым остальным ROS: это риск уже для связывания.
Поэтому набор, который идёт на робота, проверяется целиком:

  * версия пакета `ros-<дистрибутив>-rmw-zenoh-cpp` читается из `/var/lib/dpkg/status` образа — образ для этого
    не запускается (`docker create` + `docker cp`);
  * `ldd -r` на `librmw_zenoh_cpp.so` выполняется в образе под эмуляцией: неразрешённых символов и ненайденных
    библиотек быть не должно.

Состав набора — из docker/build-manifest.yaml: службы трёх плат под платформу робота, с тегом сборки.

    check_rmw_zenoh_set.py --docker-tag test --image-tag test-39ad7da
    check_rmw_zenoh_set.py --docker-tag dev --image-tag dev-a2c6e05 --image <ещё образ>   # например консоль площадки

Версии сравниваются по части автора (0.10.9 из 0.10.9-1resolute.20261210.231843): хвост называет пересборку
синхронизации, поведение на проводе у неё то же. Разный хвост — предупреждение, не отказ.
Образ без пакета (supercollider) в сравнение не идёт и назван в отчёте.

Код возврата: 0 — набор согласован; 1 — версии разошлись, библиотека не связана или образ не прочитан;
2 — скрипт вызван неверно.
Тесты: scripts/ci/tests/test_check_rmw_zenoh_set.py.
"""

from __future__ import annotations

import argparse
import importlib.util
import io
import os
import subprocess
import sys
import tarfile
from pathlib import Path
from typing import Any, NamedTuple

REPO_ROOT = Path(__file__).resolve().parents[2]
DPKG_STATUS = "/var/lib/dpkg/status"
LDD_TROUBLE = ("undefined symbol", "not found")


def _load_gen_build_matrix():
    path = REPO_ROOT / "scripts" / "ci" / "gen_build_matrix.py"
    spec = importlib.util.spec_from_file_location("gen_build_matrix", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Finding(NamedTuple):
    image: str
    version: str | None  # полная версия пакета; None — пакета в образе нет
    vendor: str | None  # версия zenoh-cpp-vendor
    ldd_trouble: list[str]  # строки ldd -r с неразрешённым символом или ненайденной библиотекой
    error: str | None  # образ не прочитан или ldd не выполнен


class DockerError(RuntimeError):
    pass


def docker(*arguments: str, timeout: int = 300) -> subprocess.CompletedProcess:
    return subprocess.run(
        ["docker", *arguments], capture_output=True, stdin=subprocess.DEVNULL, timeout=timeout, check=False
    )


def set_images(
    manifest: dict[str, Any], gbm, prefix: str, ros_distro: str, image_tag: str, docker_tag: str
) -> list[str]:
    """Образы служб трёх плат под платформу робота, без повторов, в порядке манифеста."""
    images: list[str] = []
    for pi in manifest["pis"]:
        services = gbm.for_platform(manifest, gbm.services_for_pi(manifest, pi), None)
        for name, spec in services.items():
            tag = image_tag if spec.get("image_versions", False) is not False else docker_tag
            context = gbm.BuildContext("", "", "", ros_distro, "", tag)
            image = f"{prefix}:{gbm.tag_basename(name, spec, context)}"
            if image not in images:
                images.append(image)
    return images


def package_versions(status_text: str, packages: list[str]) -> dict[str, str]:
    """Версии установленных пакетов из текста /var/lib/dpkg/status."""
    found: dict[str, str] = {}
    for stanza in status_text.split("\n\n"):
        fields = dict(line.split(": ", 1) for line in stanza.splitlines() if ": " in line and not line.startswith(" "))
        if fields.get("Package") in packages and fields.get("Status", "").endswith(" installed"):
            found[fields["Package"]] = fields.get("Version", "")
    return found


def read_dpkg_status(image: str, platform: str) -> str:
    """Текст /var/lib/dpkg/status образа. Образ не запускается: создаётся контейнер, из него берётся файл."""
    if docker("image", "inspect", image).returncode != 0:
        pulled = docker("pull", "--quiet", "--platform", platform, image, timeout=1800)
        if pulled.returncode != 0:
            reason = pulled.stderr.decode("utf-8", "replace").strip()[-200:]
            raise DockerError(f"образа нет локально, и скачать не вышло: {reason}")
    created = docker("create", "--platform", platform, image)
    if created.returncode != 0:
        raise DockerError(f"docker create: {created.stderr.decode('utf-8', 'replace').strip()[-200:]}")
    container = created.stdout.decode().strip()
    try:
        copied = docker("cp", f"{container}:{DPKG_STATUS}", "-")
        if copied.returncode != 0:
            raise DockerError(f"в образе нет {DPKG_STATUS}: {copied.stderr.decode('utf-8', 'replace').strip()[-200:]}")
        with tarfile.open(fileobj=io.BytesIO(copied.stdout)) as archive:
            member = archive.extractfile(archive.getmembers()[0])
            return member.read().decode("utf-8", "replace") if member else ""
    finally:
        docker("rm", "-f", container)


def ldd_trouble(image: str, platform: str, library: str) -> list[str]:
    """Строки `ldd -r` с бедой. DockerError — ldd не выполнился или не показал связанную библиотеку."""
    done = docker("run", "--rm", "--platform", platform, "--entrypoint", "ldd", image, "-r", library, timeout=600)
    output = (done.stdout + done.stderr).decode("utf-8", "replace")
    lines = [line.strip() for line in output.splitlines() if line.strip()]
    trouble = [line for line in lines if any(mark in line for mark in LDD_TROUBLE)]
    # Без строк «=> /путь» ldd ничего не связал: эмулятор не сработал, файла нет или это не библиотека.
    if not any(" => /" in line for line in lines):
        raise DockerError(
            f"ldd -r не показал ни одной связанной библиотеки (код {done.returncode}): {output.strip()[-200:]}"
        )
    return trouble


def examine(image: str, ros_distro: str, platform: str, with_ldd: bool) -> Finding:
    package = f"ros-{ros_distro}-rmw-zenoh-cpp"
    vendor_package = f"ros-{ros_distro}-zenoh-cpp-vendor"
    try:
        versions = package_versions(read_dpkg_status(image, platform), [package, vendor_package])
        version = versions.get(package)
        trouble: list[str] = []
        if version is not None and with_ldd:
            trouble = ldd_trouble(image, platform, f"/opt/ros/{ros_distro}/lib/librmw_zenoh_cpp.so")
        return Finding(image, version, versions.get(vendor_package), trouble, None)
    except (DockerError, subprocess.TimeoutExpired, tarfile.TarError, IndexError) as error:
        return Finding(image, None, None, [], str(error))


def upstream(version: str) -> str:
    """Часть версии от автора: 0.10.9 из 0.10.9-1resolute.20261210.231843."""
    return version.rsplit("-", 1)[0] if "-" in version else version


def verdict(findings: list[Finding]) -> tuple[list[str], list[str]]:
    """(отказы, предупреждения) по набору."""
    errors: list[str] = []
    warnings: list[str] = []
    for finding in findings:
        if finding.error:
            errors.append(f"{finding.image}: не проверен — {finding.error}")
        for line in finding.ldd_trouble:
            errors.append(f"{finding.image}: librmw_zenoh_cpp.so не связана — {line}")
    with_package = [finding for finding in findings if finding.version]
    if not with_package and not errors:
        errors.append("ни в одном образе набора нет пакета rmw_zenoh: проверять нечего, набор назван неверно")
    by_upstream: dict[str, list[str]] = {}
    for finding in with_package:
        by_upstream.setdefault(upstream(finding.version), []).append(finding.image)
    if len(by_upstream) > 1:
        groups = "; ".join(f"{version}: {', '.join(images)}" for version, images in sorted(by_upstream.items()))
        errors.append(f"в наборе разные версии rmw_zenoh — узлы таких образов друг друга не услышат. {groups}")
    full = sorted({finding.version for finding in with_package})
    if len(by_upstream) == 1 and len(full) > 1:
        warnings.append(
            "версия автора одна, пересборки синхронизации разные: " + ", ".join(full) + ". Набор собран не разом"
        )
    return errors, warnings


def report(findings: list[Finding], errors: list[str], warnings: list[str]) -> str:
    lines = ["| образ | rmw_zenoh | zenoh-cpp-vendor | ldd -r |", "|---|---|---|---|"]
    for finding in findings:
        name = finding.image.rsplit(":", 1)[-1]
        if finding.error:
            lines.append(f"| `{name}` | не проверен | | {finding.error[:80]} |")
        elif finding.version is None:
            lines.append(f"| `{name}` | пакета нет — в сравнение не идёт | | |")
        else:
            ldd = "не связана: " + str(len(finding.ldd_trouble)) if finding.ldd_trouble else "чисто"
            lines.append(f"| `{name}` | {finding.version} | {finding.vendor or '—'} | {ldd} |")
    lines.append("")
    lines += [f"ОТКАЗ: {error}" for error in errors]
    lines += [f"Предупреждение: {warning}" for warning in warnings]
    if not errors:
        versions = sorted({upstream(finding.version) for finding in findings if finding.version})
        count = sum(1 for finding in findings if finding.version)
        lines.append(f"Набор согласован: rmw_zenoh {', '.join(versions)} в {count} образах.")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--docker-tag", required=True, help="тег канала: dev, test или latest")
    parser.add_argument("--image-tag", required=True, help="тег сборки набора, например test-39ad7da")
    parser.add_argument(
        "--prefix", default="", help="репозиторий образов (по умолчанию defaults.registry.local манифеста)"
    )
    parser.add_argument("--ros-distro", default="", help="дистрибутив (по умолчанию ROS_DISTRO или манифест)")
    parser.add_argument("--platform", default="", help="платформа образов (по умолчанию defaults.platform манифеста)")
    parser.add_argument("--image", action="append", default=[], help="ещё образ для сверки; можно повторять")
    parser.add_argument("--no-ldd", action="store_true", help="не запускать ldd -r (нет эмулятора): только версии")
    parser.add_argument("--manifest", default=str(REPO_ROOT / "docker" / "build-manifest.yaml"))
    args = parser.parse_args(argv)

    gbm = _load_gen_build_matrix()
    manifest = gbm.load_manifest(args.manifest)
    defaults = manifest.get("defaults") or {}
    ros_distro = args.ros_distro or os.environ.get("ROS_DISTRO") or defaults.get("ros_distro", "")
    platform = args.platform or defaults.get("platform", "linux/arm64")
    prefix = args.prefix or (defaults.get("registry") or {}).get("local", "")
    if not ros_distro or not prefix:
        print("check_rmw_zenoh_set: не заданы дистрибутив или репозиторий образов", file=sys.stderr)
        return 2
    images = set_images(manifest, gbm, prefix, ros_distro, args.image_tag, args.docker_tag) + args.image
    findings = [examine(image, ros_distro, platform, not args.no_ldd) for image in images]
    errors, warnings = verdict(findings)
    text = report(findings, errors, warnings)
    print(text)
    summary = os.environ.get("GITHUB_STEP_SUMMARY")
    if summary:
        with open(summary, "a", encoding="utf-8") as handle:
            handle.write(f"### Набор образов: rmw_zenoh ({ros_distro}, {args.image_tag})\n\n{text}\n")
    for error in errors:
        print(f"::error title=Набор образов: rmw_zenoh (#6302)::{error}")
    for warning in warnings:
        print(f"::warning title=Набор образов: rmw_zenoh (#6302)::{warning}")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
