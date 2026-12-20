#!/usr/bin/env python3
"""Можно ли запускать сборку мусора реестра с --delete-untagged (#5938).

Читает файловое хранилище реестра (registry:2, драйвер filesystem) — без сети и без записи.

`registry garbage-collect --delete-untagged` удаляет в каждом репозитории манифесты, на которые не указывает
ни один тег этого репозитория. Это прежние версии плавающих тегов (`*-buildcache`, `*-humble-dev`): без флага
они копятся вечно (16.12.2026: 3361 манифест, ~98 ГБ). Но тот же флаг удалил бы и нужное:

1. дочерние манифесты индекса (multi-arch), на который указывает тег: у детей своих тегов нет, а registry 2.8
   их удаляет (известная ошибка). Дети-слои кеша сборки — не манифесты, их это не касается;
2. образ, названный по digest в релизе (`release.yaml`), если тега у образа больше нет: релиз под указателем
   канала (dev/test/stable), под ручным указателем (rollback/humble-final, #6302) и любой релиз, который
   сейчас скачивается целиком.

Код выхода: 0 — можно с --delete-untagged; 3 — нельзя (причины в выводе); 2 — хранилище не прочитано.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

MT_RELEASE = "application/vnd.robbox.release.manifest.v1+yaml"
PIN_RE = re.compile(r"([\w.:/-]+)@(sha256:[0-9a-f]{64})")
SAFE = 0
UNREADABLE = 2
UNSAFE = 3
# Указатели, релиз под которыми защищён всегда: каналы сборки и ручные (#6302). Тот же список — умолчание
# RELEASE_CHANNELS в cleanup_registry.sh и BUILD_CHANNELS + HELD_POINTERS в scripts/build/release.py; уборка
# тегов и этот сторож читают одну переменную окружения, поэтому и умолчание у них одно (сверяет
# tests/unit/scripts/test_registry_gc.py). Разница с «просто релизом»: под указателем защищено и то, что осталось
# от релиза, из которого образ уже пропал, а непрочитанный релиз запрещает --delete-untagged.
DEFAULT_CHANNELS = "dev test stable rollback humble-final"


@dataclass
class Repo:
    name: str
    live: set[str] = field(default_factory=set)
    targets: dict[str, str] = field(default_factory=dict)

    @property
    def untagged(self) -> set[str]:
        return self.live - set(self.targets.values())


def read_text(path: Path) -> str | None:
    try:
        return path.read_text(encoding="utf-8").strip()
    except OSError:
        return None


def blob_path(storage: Path, digest: str) -> Path:
    algorithm, hex_digest = digest.split(":", 1)
    return storage / "blobs" / algorithm / hex_digest[:2] / hex_digest / "data"


def load_json(storage: Path, digest: str) -> dict | None:
    try:
        return json.loads(blob_path(storage, digest).read_bytes())
    except (OSError, ValueError):
        return None


def scan_repos(storage: Path) -> dict[str, Repo]:
    root = storage / "repositories"
    repos: dict[str, Repo] = {}
    for manifests in sorted(root.rglob("_manifests")):
        name = manifests.parent.relative_to(root).as_posix()
        repo = Repo(name)
        revisions = manifests / "revisions" / "sha256"
        if revisions.is_dir():
            for entry in revisions.iterdir():
                if (entry / "link").is_file():
                    repo.live.add("sha256:" + entry.name)
        tags = manifests / "tags"
        if tags.is_dir():
            for entry in tags.iterdir():
                digest = read_text(entry / "current" / "link")
                if digest and digest in repo.live:
                    repo.targets[entry.name] = digest
        repos[name] = repo
    return repos


def is_manifest_type(media_type: str) -> bool:
    return "manifest" in media_type or "image.index" in media_type


def index_children_without_tag(storage: Path, repo: Repo) -> list[str]:
    problems = []
    for tag, digest in sorted(repo.targets.items()):
        manifest = load_json(storage, digest)
        if not manifest:
            continue
        for child in manifest.get("manifests") or []:
            child_digest = child.get("digest", "")
            if not is_manifest_type(child.get("mediaType", "")):
                continue
            if child_digest in repo.untagged:
                problems.append(
                    f"{repo.name}: дочерний манифест {child_digest[:19]}… индекса под тегом {tag} без своего тега"
                )
    return problems


def local_repo_of(reference: str, repos: dict[str, Repo]) -> str | None:
    """`<адрес>:5000/krikz/rob_box[:тег]` -> `krikz/rob_box`; внешний образ -> None."""
    head, _, last = reference.rpartition("/")
    last = last.split(":", 1)[0]
    path = f"{head}/{last}" if head else last
    matches = [name for name in repos if path == name or path.endswith("/" + name)]
    return max(matches, key=len) if matches else None


def release_pins(
    storage: Path, release: Repo
) -> dict[str, list[tuple[str, str]] | None]:
    """тег релиза -> [(ссылка, digest)]; None — релиз не прочитан."""
    result: dict[str, list[tuple[str, str]] | None] = {}
    for tag, digest in sorted(release.targets.items()):
        manifest = load_json(storage, digest)
        layer = None
        if manifest:
            layer = next(
                (
                    item
                    for item in manifest.get("layers") or []
                    if item.get("mediaType") == MT_RELEASE
                ),
                None,
            )
        if not layer:
            result[tag] = None
            continue
        try:
            body = (
                blob_path(storage, layer["digest"])
                .read_bytes()
                .decode("utf-8", "replace")
            )
        except OSError:
            result[tag] = None
            continue
        result[tag] = PIN_RE.findall(body)
    return result


def check(
    storage: Path, release_repo: str, channels: list[str]
) -> tuple[int, list[str]]:
    lines = [f"хранилище: {storage}"]
    if not (storage / "repositories").is_dir():
        return UNREADABLE, lines + ["ИТОГ: хранилище не прочитано (нет repositories/)"]
    repos = scan_repos(storage)
    problems: list[str] = []
    for repo in repos.values():
        lines.append(
            f"  {repo.name}: живых манифестов {len(repo.live)}, под тегами {len(set(repo.targets.values()))}, "
            f"без тегов {len(repo.untagged)}"
        )
        problems.extend(index_children_without_tag(storage, repo))

    release = repos.get(release_repo)
    if release:
        pins_by_release = release_pins(storage, release)
        protected: dict[tuple[str, str], str] = {}
        whole = 0
        for tag, pins in pins_by_release.items():
            if pins is None:
                if tag in channels:
                    problems.append(
                        f"релиз под указателем канала {tag} не прочитан — что защищать, неизвестно"
                    )
                continue
            local = [
                (local_repo_of(reference, repos), digest) for reference, digest in pins
            ]
            local = [(name, digest) for name, digest in local if name]
            pullable = all(digest in repos[name].live for name, digest in local)
            whole += pullable
            if tag in channels or pullable:
                for name, digest in local:
                    protected.setdefault(
                        (name, digest),
                        f"канал {tag}" if tag in channels else f"релиз {tag}",
                    )
        lines.append(
            f"тегов релизов {len(pins_by_release)}, указатели каналов: "
            f"{', '.join(t for t in channels if t in pins_by_release) or 'нет'}; скачиваются целиком: {whole}"
        )
        for (name, digest), holder in sorted(protected.items()):
            if digest in repos[name].untagged:
                problems.append(
                    f"{holder}: образ {name}@{digest[:19]}… держится только историей тегов"
                )
    else:
        lines.append(f"репозитория релизов {release_repo} нет")

    if problems:
        return UNSAFE, lines + ["ИТОГ: --delete-untagged нельзя"] + [
            f"  - {problem}" for problem in problems
        ]
    return SAFE, lines + ["ИТОГ: можно с --delete-untagged"]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "storage", type=Path, help="каталог docker/registry/v2 хранилища реестра"
    )
    arguments = parser.parse_args(argv)
    code, lines = check(
        arguments.storage,
        os.environ.get("RELEASE_REPO", "krikz/rob_box/release"),
        os.environ.get("RELEASE_CHANNELS", DEFAULT_CHANNELS).split(),
    )
    print("\n".join(lines))
    return code


if __name__ == "__main__":
    sys.exit(main())
