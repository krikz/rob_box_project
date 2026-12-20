#!/usr/bin/env python3
"""Справка для итога job'а базы: отстала ли база от своего upstream. Ничего не собирает.

    base_upstream_report.py --dockerfile docker/base/Dockerfile.ros2-zenoh \\
        --image localhost:5000/krikz/rob_box_base:ros2-zenoh-lyrical-in-0123456789ab \\
        --build-args "APT_PROXY=..." [--platform linux/arm64] [--summary "$GITHUB_STEP_SUMMARY"]

С #6657 база с неизменёнными входами не пересобирается, и новый upstream
(ros:lyrical-ros-base по плавающему тегу) она сама больше не подхватывает —
только правкой входов или force_rebuild. Чтобы отставание было видно без
автосборки, job базы печатает одну строку:

  * FROM по плавающему тегу — его digest сейчас и собрана ли база на нём: слои
    текущего upstream под платформу сборки должны быть началом слоёв базы;
  * FROM закреплён по digest — закреплённый digest и куда тег смотрит сейчас;
  * FROM своей базы (build-arg BASE_IMAGE из нашего реестра) — сверка не нужна.

На исход job'а не влияет: Docker Hub не ответил — строка говорит об этом, код
возврата 0. Стоит одного обращения к Docker Hub за запуск (индекс и манифест
платформы).
"""

from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "host" / "chuangong"))

from chuangong.registry import Registry, RegistryError  # noqa: E402

_VAR = re.compile(r"\$\{([A-Za-z_][A-Za-z0-9_]*)(?::-([^}]*))?\}|\$([A-Za-z_][A-Za-z0-9_]*)")


class ReportError(RuntimeError):
    """Справку составить нельзя: сведения о upstream или базе не прочитаны."""


def final_from(text: str, build_args: dict[str, str]) -> str:
    """Образ из FROM последней стадии: ARG до первого FROM подставлены (build-arg важнее умолчания),
    ссылка на предыдущую стадию (`FROM build`) раскрыта до её образа."""
    args: dict[str, str] = {}
    stages: dict[str, str] = {}
    image = ""
    seen_from = False
    pending = ""

    def substitute(match: re.Match) -> str:
        name = match.group(1) or match.group(3)
        return args.get(name, "") or (match.group(2) or "")

    for raw in text.replace("\r\n", "\n").split("\n"):
        stripped = raw.strip()
        if stripped.startswith("#") or (not stripped and not pending):
            continue
        if stripped.endswith("\\"):
            pending += stripped[:-1] + " "
            continue
        logical, pending = (pending + stripped).strip(), ""
        keyword, _, rest = logical.partition(" ")
        keyword = keyword.upper()
        if keyword == "ARG" and not seen_from:
            name, _, default = rest.strip().partition("=")
            args[name] = build_args.get(name, default.strip().strip("\"'"))
        elif keyword == "FROM":
            seen_from = True
            tokens = [token for token in rest.split() if not token.startswith("--")]
            if not tokens:
                continue
            image = _VAR.sub(substitute, tokens[0])
            image = stages.get(image, image)
            if len(tokens) >= 3 and tokens[1].upper() == "AS":
                stages[tokens[2]] = image
    if not image:
        raise ReportError("в Dockerfile нет FROM")
    return image


def own_base(image: str, own_prefixes: list[str]) -> bool:
    return any(image.startswith(prefix) for prefix in own_prefixes)


def _imagetools(ref: str, template: str) -> object:
    result = subprocess.run(
        ["docker", "buildx", "imagetools", "inspect", "--format", template, "--", ref],
        capture_output=True,
        text=True,
        timeout=120,
    )
    if result.returncode != 0:
        detail = (result.stderr or result.stdout).strip().splitlines()
        raise ReportError(f"{ref}: {detail[-1] if detail else f'код {result.returncode}'}")
    try:
        return json.loads(result.stdout)
    except ValueError as exc:
        raise ReportError(f"{ref}: ответ не JSON") from exc


def _platform_digest(manifest: dict, platform: str) -> str | None:
    os_name, arch = platform.split("/", 1)
    arch = arch.split("/", 1)[0]
    for item in manifest.get("manifests") or []:
        target = item.get("platform") or {}
        if target.get("os") == os_name and target.get("architecture") == arch:
            return item.get("digest")
    return None


def _repository(image: str) -> str:
    """`name:tag@digest` → `name`."""
    name = image.split("@", 1)[0]
    last = name.rsplit("/", 1)[-1]
    return name.rsplit(":", 1)[0] if ":" in last else name


def base_diff_ids(registry: Registry, image: str) -> list[str]:
    _, rest = image.split("/", 1)
    repo, tag = rest.rsplit(":", 1)
    _, manifest = registry.get_manifest(repo, tag)
    config = json.loads(registry.get_blob(repo, manifest["config"]["digest"], max_size=4 * 1024 * 1024))
    return list(config["rootfs"]["diff_ids"])


def report(
    name: str,
    dockerfile_text: str,
    image: str,
    build_args: dict[str, str],
    platform: str,
    registry: Registry,
    own_prefixes: list[str],
) -> str:
    upstream = final_from(dockerfile_text, build_args)
    if own_base(upstream, own_prefixes):
        return f"{name}: FROM своей базы `{upstream}` — сверка upstream не нужна"
    try:
        if "@" in upstream:
            tag_ref, pinned = upstream.split("@", 1)
            manifest = _imagetools(tag_ref, "{{json .Manifest}}")
            current = manifest.get("digest", "?")
            children = {item.get("digest") for item in manifest.get("manifests") or []}
            if pinned == current or pinned in children:
                return f"{name}: FROM закреплён `{upstream}`; тег `{tag_ref}` смотрит туда же"
            return (
                f"{name}: FROM закреплён `{upstream}`; тег `{tag_ref}` сдвинулся — сейчас `{current}`. "
                "Обновить базу — правкой закрепления в Dockerfile"
            )
        manifest = _imagetools(upstream, "{{json .Manifest}}")
        current = manifest.get("digest", "?")
        child = _platform_digest(manifest, platform) if manifest.get("manifests") else current
        if not child:
            raise ReportError(f"{upstream}: нет образа под {platform}")
        config = _imagetools(f"{_repository(upstream)}@{child}", "{{json .Image}}")
        if "rootfs" not in config:  # индекс под одной ссылкой: {платформа: config}
            config = config.get(platform) or {}
        upstream_layers = list((config.get("rootfs") or {}).get("diff_ids") or [])
        ours = base_diff_ids(registry, image)
    except (ReportError, RegistryError, KeyError, ValueError, subprocess.TimeoutExpired) as exc:
        return f"{name}: upstream `{upstream}` не прочитан ({exc}) — справка пропущена"
    created = str(config.get("created") or "")[:10] or "?"
    head = f"{name}: upstream `{upstream}` сейчас `{current}` ({platform} от {created})"
    if upstream_layers and ours[: len(upstream_layers)] == upstream_layers:
        return f"{head}; база собрана на нём"
    return f"{head}; база собрана на более старом — обновить: force_rebuild или правка входов базы"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    parser.add_argument("--dockerfile", required=True)
    parser.add_argument("--image", required=True, help="Образ базы в локальном реестре: <реестр>/<репозиторий>:<тег>")
    parser.add_argument("--build-args", default="", help="build-args сборки, KEY=VAL по строке")
    parser.add_argument("--platform", default="linux/arm64")
    parser.add_argument("--summary", default="", help="Файл итога job'а ($GITHUB_STEP_SUMMARY)")
    parser.add_argument("--name", default="", help="Имя базы для строки (по умолчанию — из тега)")
    args = parser.parse_args(argv)

    build_args = dict(
        line.split("=", 1) for line in args.build_args.splitlines() if "=" in line
    )
    host, rest = args.image.split("/", 1)
    repository = rest.rsplit(":", 1)[0]
    own_prefixes = [f"{host}/{repository}:", f"ghcr.io/{repository}:"]
    name = args.name or rest.rsplit(":", 1)[1].split("-in-", 1)[0]
    try:
        text = Path(args.dockerfile).read_text(encoding="utf-8")
        line = report(name, text, args.image, build_args, args.platform, Registry(f"http://{host}"), own_prefixes)
    except (OSError, ReportError) as exc:
        line = f"{name}: справка об upstream не составлена ({exc})"
    print(line)
    if args.summary:
        with open(args.summary, "a", encoding="utf-8") as fh:
            fh.write(f"- {line}\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
