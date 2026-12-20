#!/usr/bin/env python3
"""Релиз как артефакт (ADR-0168, фаза B; rbt_infra ADR-0003 §4.1): собрать, подписать, проверить, опубликовать.

    release.py build   --release 2026.11.09-1 --channel dev --image-tag dev-b704404 --docker-tag dev \
                       --resolve-registry http://localhost:5000 --out out/        # или --digests digests.json
    release.py sign    --dir out/ --key secret.key        # ключ — файл или env CHUANGONG_SIGNING_KEY
    release.py verify  --dir out/ --pubkey release.pub    # подпись + схема + sha256 бандлов
    release.py image-versions --dir out/ --role vision    # текст .image-versions.<tag> из релиза (stdout)
    release.py publish --dir out/ --registry http://localhost:5000 [--no-channel-tag]
    release.py point   --release dev-a2c6e05-1548 --as rollback --registry http://localhost:5000
    release.py pointers --registry http://localhost:5000  # куда смотрят указатели каналов и ручные

Что в релизе (формат — host/chuangong/chuangong/release_format.py, единственный источник):
  * образы роли по digest — список сервисов берётся из docker/<роль>/docker-compose.yaml (то, что роль реально
    запускает), имя тега — из docker/build-manifest.yaml (`*_TAG` → SHA-тег, без поля → изменяемый тег канала);
    свой образ с постоянным тегом (роутер zenoh, ADR-0179) назван в compose целиком и идёт сюда же, под именем
    сервиса compose;
  * бандл роли — детерминированный tar.gz (mtime 0, uid 0, сортировка) из git-файлов `BUNDLE_PATHS[роль]`
    и build-манифеста, без секретов (`.env.secrets` не отслеживается и ещё раз отсекается здесь);
  * манифест ресурсного пака (sha256), хостовые миграции, compat.min_previous.

Ничего не меняет в текущем деплое: `.image-versions.*` в репо не трогает. В L: Build All Services зовётся
последними шагами job'а summary с continue-on-error (ADR-0168 §5 п. 2). Подпись — minisign (решение Шифу 09.11).
"""

from __future__ import annotations

import argparse
import gzip
import hashlib
import importlib.util
import io
import json
import os
import re
import subprocess
import sys
import tarfile
from datetime import datetime, timezone
from functools import cache
from pathlib import Path
from typing import Any, Callable, Iterable

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "host" / "chuangong"))

from chuangong import minisign  # noqa: E402
from chuangong import release_format as rf  # noqa: E402
from chuangong.registry import MANIFEST_ACCEPT, Registry, RegistryError  # noqa: E402

BUILD_MANIFEST = "docker/build-manifest.yaml"
RESOURCE_PACK_MANIFEST = "docker/vision/scripts/resource_pack/manifest.yaml"

# Что едет в бандл роли: каталог роли и всё, на что её compose ссылается через ../ (гард в тестах сверяет).
# src/* — только пакеты, которые compose роли монтирует целиком (не весь src/).
BUNDLE_PATHS: dict[str, tuple[str, ...]] = {
    "main": (
        "docker/main",
        "docker/common",
        "host/main",
        "src/rob_box_description",
        "src/rob_box_teleop",
    ),
    "vision": (
        "docker/vision",
        "docker/common",
        "host/vision",
        "scripts/setup/ensure_hailo_driver.sh",
    ),
    # Скрипт ресурсного пака живёт в docker/vision, но им пользуется и Sound Pi (L: Deploy and Verify).
    "sound": (
        "docker/sound",
        "docker/common",
        "sound_pack",
        "migrations",
        "docker/vision/scripts/resource_pack",
    ),
}
# Хостовые шаги, которые деплой сегодня делает до compose up (фаза C исполнит их из бандла).
MIGRATIONS: dict[str, list[str]] = {
    "main": [],
    "vision": ["scripts/setup/ensure_hailo_driver.sh"],
    "sound": [],
}
RESOURCE_PACK_ROLES = ("vision", "sound")
_SECRET_NAMES = re.compile(r"(^|/)\.env\.(secrets|local)$|\.secrets$|\.key$")
_OWN_IMAGE = re.compile(
    r"^\$\{SERVICE_IMAGE_PREFIX:-[^}]+\}:(?P<svc>[a-z0-9-]+?)-\$\{(ROS_DISTRO|IMAGE_TAG)"
)
# Свой образ с постоянным тегом (ADR-0179, роутер zenoh): тег называет версию и исправление и стоит в compose
# целиком. От коммита сервисов и канала он не зависит, в docker/build-manifest.yaml такого образа нет.
_OWN_STATIC_IMAGE = re.compile(
    r"^\$\{SERVICE_IMAGE_PREFIX:-[^}]+\}:(?P<tag>[a-z0-9][a-z0-9._-]*)$"
)
# digest образа: плавающий тег и пустая строка сюда не проходят (сборка отказывает).
_DIGEST_RE = re.compile(r"^sha256:[0-9a-f]{64}$")
# Указатели каналов двигает сборка (publish). Эти — ручные (`point`), для релиза, который надо уметь скачать и
# после того, как канал ушёл вперёд (#6302):
#   rollback      точка возврата перед сменой дистрибутива ROS — релиз, который стоит на роботе;
#   humble-final  последний релиз на Humble, когда робот переведён окончательно.
# Ночная уборка реестра держит образы релиза под любым из них: тот же список стоит умолчанием RELEASE_CHANNELS в
# docker/build/scripts/cleanup_registry.sh (сверяет tests/unit/scripts/test_cleanup_registry_floating_tags.py).
BUILD_CHANNELS = ("dev", "test", "stable")
HELD_POINTERS = ("rollback", "humble-final")


class BuildError(RuntimeError):
    pass


def require_digest(tag: str, resolve: Callable[[str], str]) -> str:
    """`resolve(тег) → sha256:…`. Нет образа / плавающий тег / пусто — BuildError, не тихое ``."""
    try:
        digest = resolve(tag)
    except KeyError as exc:
        raise BuildError(f"образ {tag!r}: нет digest в таблице/реестре") from exc
    except (
        Exception
    ) as exc:  # RegistryError и прочие сбои резолва — тот же отказ сборки
        if isinstance(exc, BuildError):
            raise
        raise BuildError(
            f"образ {tag!r}: нет digest в таблице/реестре ({exc})"
        ) from exc
    if not isinstance(digest, str) or not _DIGEST_RE.match(digest):
        raise BuildError(
            f"образ {tag!r}: нужен digest sha256:…, получено {digest!r} (плавающий тег нельзя)"
        )
    return digest


def pin_external_image(image: str, resolve: Callable[[str], str]) -> str:
    """Сторонний compose-образ → `name[:tag]@sha256:…`. Плавающий тег без digest — BuildError.

    `resolve` ключ — полный ref из compose (например ``eclipse/zenoh:1.6.2``). Digest
    не выдумываем: нет в таблице/реестре → отказ сборки (adopt иначе blocked).
    """
    if rf.is_pinned_ref(image):
        return image
    digest = require_digest(image, resolve)
    return f"{image}@{digest}"


def tag_digest_map(
    release: dict[str, Any], role: str, manifest: dict[str, Any]
) -> dict[str, str]:
    """`{TAG_VAR: sha256:…}` для сервисов роли с image_versions — сверка бандла сервис→digest."""
    services = all_services(manifest)
    out: dict[str, str] = {}
    for name, ref in release["roles"][role]["images"].items():
        var = services.get(name, {}).get("image_versions", False)
        if not var:
            continue
        ref_s = str(ref)
        if "@" not in ref_s:
            raise rf.ReleaseError(f"{role}: images.{name} без digest: {ref_s!r}")
        out[str(var)] = ref_s.split("@", 1)[1]
    return out


def _load_gen_build_matrix():
    spec = importlib.util.spec_from_file_location(
        "gen_build_matrix", REPO_ROOT / "scripts" / "ci" / "gen_build_matrix.py"
    )
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


GBM = _load_gen_build_matrix()


# --- состав роли ----------------------------------------------------------------------------------------------


def compose_images(compose: dict[str, Any]) -> tuple[list[str], list[str]]:
    """(наши сервисы-образы, сторонние образы) из compose роли — все профили.

    Свой образ с постоянным тегом сюда не входит: его отдаёт `compose_static_images`.
    """
    own, external = set(), set()
    for svc in (compose.get("services") or {}).values():
        image = (svc or {}).get("image")
        if not image:
            continue
        m = _OWN_IMAGE.match(image)
        if m:
            own.add(m.group("svc"))
        elif _OWN_STATIC_IMAGE.match(image):
            continue
        elif "${" in image:
            raise BuildError(
                f"образ {image!r}: не наш шаблон и не литерал — не знаю, как закрепить"
            )
        else:
            external.add(image)
    return sorted(own), sorted(external)


def compose_static_images(compose: dict[str, Any]) -> dict[str, str]:
    """`{сервис compose: тег}` своих образов с постоянным тегом — все профили.

    Ключ — имя сервиса compose, а не часть тега: по имени сервиса stage на плате подставляет digest
    релиза в override (`chuangong.stage.external_override`).
    """
    static: dict[str, str] = {}
    for name, svc in (compose.get("services") or {}).items():
        m = _OWN_STATIC_IMAGE.match(str((svc or {}).get("image") or ""))
        if m:
            static[str(name)] = m.group("tag")
    return dict(sorted(static.items()))


def all_services(manifest: dict[str, Any]) -> dict[str, dict[str, Any]]:
    out: dict[str, dict[str, Any]] = {}
    for pi in manifest["pis"]:
        out.update(GBM.services_for_pi(manifest, pi))
    return out


def image_tag_for(
    name: str, spec: dict[str, Any], image_tag: str, docker_tag: str, ros_distro: str
) -> str:
    """Тег, который compose возьмёт сегодня: `*_TAG` из .image-versions (SHA-тег) или голый тег канала."""
    tag = image_tag if spec.get("image_versions", False) is not False else docker_tag
    ctx = GBM.BuildContext("", "", "", ros_distro, "", tag)
    return GBM.tag_basename(name, spec, ctx)


def role_env_path(role: str) -> str:
    return f"docker/{role}/.env"


def role_image_prefix(repo_root: Path, role: str) -> str:
    """Имя репозитория образов роли — SERVICE_IMAGE_PREFIX из `docker/<роль>/.env`.

    Читается блоб git, тот же, что едет в бандл: по этому `.env` compose на плате соберёт
    имена образов. Своей копии адреса реестра у сборщика нет (#4375).
    """
    path = role_env_path(role)
    try:
        data = git_blobs(repo_root, [f":{path}"])[f":{path}"]
        return rf.compose_image_prefix(data.decode("utf-8"))
    except (subprocess.CalledProcessError, ValueError, IndexError) as exc:
        raise BuildError(f"{path}: не прочитан из git ({exc})") from exc
    except rf.ReleaseError as exc:
        raise BuildError(f"{path}: {exc}") from exc


def images_repository(repo_root: Path) -> str:
    """Путь репозитория образов в реестре (`krikz/rob_box`) — часть имени после хоста, одна на все роли."""
    repos = {
        role: role_image_prefix(repo_root, role).split("/", 1)[1] for role in rf.ROLES
    }
    if len(set(repos.values())) != 1:
        raise BuildError(f"роли называют репозиторий образов по-разному: {repos}")
    return repos[rf.ROLES[0]]


# --- бандл ----------------------------------------------------------------------------------------------------


def tracked_files(repo_root: Path, paths: Iterable[str]) -> list[tuple[str, str, bool]]:
    """[(путь, sha блоба в индексе, исполняемый)] — только обычные файлы git (ни ссылок, ни сабмодулей)."""
    paths = list(paths)
    out = subprocess.run(
        ["git", "-C", str(repo_root), "ls-files", "-s", "-z", "--", *paths],
        capture_output=True,
        check=True,
    ).stdout.decode()
    files = []
    for rec in filter(None, out.split("\0")):
        meta, path = rec.split("\t", 1)
        mode, blob, _stage = meta.split()
        if mode in ("100644", "100755"):
            files.append((path, blob, mode == "100755"))
    if not files:
        raise BuildError(f"в git нет файлов по путям {paths}")
    return sorted(files)


def git_blobs(repo_root: Path, shas: list[str]) -> dict[str, bytes]:
    """Содержимое блобов как в git (без autocrlf рабочей копии) — бандл одинаков на Windows и в CI."""
    proc = subprocess.run(
        ["git", "-C", str(repo_root), "cat-file", "--batch"],
        input="".join(f"{s}\n" for s in shas).encode(),
        capture_output=True,
        check=True,
    )
    data, pos, out = proc.stdout, 0, {}
    for sha in shas:
        nl = data.index(b"\n", pos)
        size = int(data[pos:nl].split()[2])
        out[sha] = data[nl + 1 : nl + 1 + size]
        pos = nl + 1 + size + 1
    return out


def build_bundle(files: Iterable[tuple[str, bytes, bool]]) -> bytes:
    """Детерминированный tar.gz: одинаковые файлы → одинаковые байты → одинаковый sha256."""
    buf = io.BytesIO()
    with gzip.GzipFile(fileobj=buf, mode="wb", mtime=0, compresslevel=9) as gz:
        with tarfile.open(fileobj=gz, mode="w", format=tarfile.PAX_FORMAT) as tf:
            for name, data, executable in sorted(files):
                if _SECRET_NAMES.search(name):
                    raise BuildError(f"{name}: похоже на секрет — в бандл не кладётся")
                info = tarfile.TarInfo(name)
                info.size = len(data)
                info.mode = 0o755 if executable else 0o644
                info.mtime = 0
                info.uid = info.gid = 0
                info.uname = info.gname = ""
                tf.addfile(info, io.BytesIO(data))
    return buf.getvalue()


def role_bundle(
    repo_root: Path, role: str, overrides: dict[str, bytes] | None = None
) -> bytes:
    """Бандл роли из git; `overrides` подменяет/добавляет файлы (байты уже готовые)."""
    files = tracked_files(repo_root, (BUILD_MANIFEST, *BUNDLE_PATHS[role]))
    blobs = git_blobs(repo_root, sorted({blob for _, blob, _ in files}))
    overrides = overrides or {}
    items: list[tuple[str, bytes, bool]] = []
    seen: set[str] = set()
    for path, blob, exe in files:
        items.append((path, overrides[path] if path in overrides else blobs[blob], exe))
        seen.add(path)
    for path, data in overrides.items():
        if path not in seen:
            items.append((path, data, False))
    return build_bundle(items)


def bundle_member(data: bytes, path: str) -> bytes | None:
    """Содержимое файла из tar.gz бандла или None, если файла нет."""
    with tarfile.open(fileobj=io.BytesIO(data), mode="r:gz") as tf:
        try:
            member = tf.getmember(path)
        except KeyError:
            return None
        if not member.isfile():
            return None
        extracted = tf.extractfile(member)
        return extracted.read() if extracted is not None else None


def image_versions_bundle_path(role: str, docker_tag: str) -> str:
    return f"docker/{role}/.image-versions.{docker_tag}"


def check_bundle_image_versions(
    release: dict[str, Any],
    role: str,
    data: bytes,
    tag_digests: dict[str, str],
) -> None:
    """`.image-versions.<docker_tag>`: каждая `*_TAG` = image_tag@sha256 сервиса, не «файл не пустой».

    Отказы: нет переменных *_TAG; значение без @sha256; digest от другого сервиса (NAV2≠teleop).
    """
    path = image_versions_bundle_path(role, release["docker_tag"])
    raw = bundle_member(data, path)
    if raw is None:
        raise rf.ReleaseError(f"{role}: в бандле нет {path}")
    image_tag = release["image_tag"]
    try:
        text = raw.decode("utf-8")
    except UnicodeDecodeError as exc:
        raise rf.ReleaseError(f"{role}: {path}: не UTF-8") from exc
    found: dict[str, str] = {}
    for line in text.splitlines():
        s = line.strip()
        if not s or s.startswith("#") or "=" not in s:
            continue
        key, val = s.split("=", 1)
        key, val = key.strip(), val.strip()
        if "@" not in val:
            raise rf.ReleaseError(
                f"{role}: {path}: {key}={val}: нет @sha256 (плавающий тег)"
            )
        tag_part, digest = val.split("@", 1)
        if tag_part != image_tag:
            raise rf.ReleaseError(
                f"{role}: {path}: {key}={val} не совпадает с image_tag релиза {image_tag!r}"
            )
        if not _DIGEST_RE.match(digest):
            raise rf.ReleaseError(f"{role}: {path}: {key}={val}: не digest")
        want = tag_digests.get(key)
        if want is None:
            raise rf.ReleaseError(
                f"{role}: {path}: {key} нет среди сервисов роли (unknown TAG)"
            )
        if digest != want:
            raise rf.ReleaseError(
                f"{role}: {path}: {key} digest другого сервиса "
                f"(ожидался {want}, получен {digest})"
            )
        found[key] = digest
    if not found:
        raise rf.ReleaseError(f"{role}: {path}: нет переменных *_TAG")
    missing = sorted(set(tag_digests) - set(found))
    if missing:
        raise rf.ReleaseError(f"{role}: {path}: нет переменных {missing}")


def check_bundle_image_prefix(release: dict[str, Any], role: str, data: bytes) -> None:
    """`.env` из бандла роли и образы роли в релизе называют репозиторий образов одинаково."""
    path = role_env_path(role)
    raw = bundle_member(data, path)
    if raw is None:
        raise rf.ReleaseError(f"{role}: в бандле нет {path}")
    try:
        text = raw.decode("utf-8")
    except UnicodeDecodeError as exc:
        raise rf.ReleaseError(f"{role}: {path}: не UTF-8") from exc
    rf.check_images_match_compose(release, role, text)


# --- релиз ----------------------------------------------------------------------------------------------------


def _role_entry(
    repo_root, role, release, services, resolve, args, manifest, git_sha, resolve_external
) -> tuple[dict[str, Any], bytes]:
    compose = yaml.safe_load(
        (repo_root / "docker" / role / "docker-compose.yaml").read_text(
            encoding="utf-8"
        )
    )
    own, external_raw = compose_images(compose)
    prefix = role_image_prefix(repo_root, role)
    if args["image_prefix"] and args["image_prefix"] != prefix:
        raise BuildError(
            f"{role}: --image-prefix {args['image_prefix']!r} не совпал с {rf.IMAGE_PREFIX_VAR}="
            f"{prefix!r} из {role_env_path(role)} — compose роли не нашёл бы образы релиза"
        )
    images = {}
    for name in own:
        if name not in services:
            raise BuildError(
                f"{role}: сервис {name} есть в compose, но нет в {BUILD_MANIFEST}"
            )
        tag = image_tag_for(
            name,
            services[name],
            args["image_tag"],
            args["docker_tag"],
            args["ros_distro"],
        )
        images[name] = f"{prefix}@{require_digest(tag, resolve)}"
    # Свой образ с постоянным тегом лежит в том же реестре; тег берётся из compose как есть.
    for name, tag in compose_static_images(compose).items():
        if name in images:
            raise BuildError(
                f"{role}: {name} — и сервис сборки, и сервис compose с образом {tag!r}: два digest под одним именем"
            )
        images[name] = f"{prefix}@{require_digest(tag, resolve)}"
    # Сторонние образы — только digest; плавающий тег без записи в таблице → BuildError.
    external = [pin_external_image(img, resolve_external) for img in external_raw]
    # Бандл не должен врать: .image-versions.<docker_tag> = тег/digest релиза, не устаревший файл из git.
    iv_stub = {
        "release": release,
        "git": git_sha,
        "image_tag": args["image_tag"],
        "roles": {role: {"images": images}},
    }
    iv_path = image_versions_bundle_path(role, args["docker_tag"])
    iv_text = image_versions_text(iv_stub, role, manifest, pinned=True)
    bundle = role_bundle(repo_root, role, overrides={iv_path: iv_text.encode("utf-8")})
    entry = {
        "bundle": {
            "file": rf.bundle_file_name(role, release),
            "sha256": rf.sha256_hex(bundle),
            "size": len(bundle),
        },
        "images": images,
        "external_images": external,
        "resource_pack": None,
        "migrations": list(MIGRATIONS[role]),
    }
    if role in RESOURCE_PACK_ROLES:
        data = git_blobs(repo_root, [f":{RESOURCE_PACK_MANIFEST}"])[
            f":{RESOURCE_PACK_MANIFEST}"
        ]
        entry["resource_pack"] = {
            "manifest": RESOURCE_PACK_MANIFEST,
            "sha256": rf.sha256_hex(data),
        }
    release_stub = {
        "image_tag": args["image_tag"],
        "docker_tag": args["docker_tag"],
        "roles": {role: entry},
    }
    check_bundle_image_versions(
        release_stub, role, bundle, tag_digest_map(release_stub, role, manifest)
    )
    return entry, bundle


def build_release(
    repo_root: Path,
    release: str,
    channel: str,
    git_sha: str,
    image_tag: str,
    docker_tag: str,
    resolve: Callable[[str], str],
    image_prefix: str | None = None,
    min_previous: str | None = None,
    created: str | None = None,
    *,
    resolve_external: Callable[[str], str] | None = None,
) -> tuple[dict[str, Any], dict[str, bytes]]:
    """Собрать release и бандлы. Сторонний резолвер принимает полный ref образа.

    Образы роли называются по `SERVICE_IMAGE_PREFIX` из её `.env`. `image_prefix` — только сверка:
    задан и не совпал с `.env` роли — BuildError.
    """
    rf.check_release_name(release)
    manifest = GBM.load_manifest(repo_root / BUILD_MANIFEST)
    services = all_services(manifest)
    args = {
        "image_tag": image_tag,
        "docker_tag": docker_tag,
        "image_prefix": image_prefix,
        "ros_distro": manifest["defaults"]["ros_distro"],
    }
    roles, bundles = {}, {}
    external_resolver = resolve if resolve_external is None else resolve_external
    for role in rf.ROLES:
        roles[role], bundles[role] = _role_entry(
            repo_root, role, release, services, resolve, args, manifest, git_sha, external_resolver
        )
    doc = {
        "schema": rf.SCHEMA,
        "release": release,
        "channel": channel,
        "git": git_sha,
        "created": created or datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "image_tag": image_tag,
        "docker_tag": docker_tag,
        "roles": roles,
        "compat": {"min_previous": min_previous},
    }
    rf.validate(doc)
    return doc, bundles


def write_release_dir(
    out: Path, release: dict[str, Any], bundles: dict[str, bytes]
) -> None:
    out.mkdir(parents=True, exist_ok=True)
    (out / rf.RELEASE_FILE).write_bytes(rf.dumps(release))
    for role, data in bundles.items():
        (out / release["roles"][role]["bundle"]["file"]).write_bytes(data)


def sign_release_dir(out: Path, secret_text: str) -> None:
    data = (out / rf.RELEASE_FILE).read_bytes()
    release = rf.loads(data)
    trusted = f"release:{release['release']} channel:{release['channel']} git:{release['git']}"
    sig = minisign.sign(
        data,
        minisign.load_secret_key(secret_text),
        trusted,
        "rob_box release signature",
    )
    (out / rf.SIGNATURE_FILE).write_text(sig, encoding="utf-8")


def verify_release_dir(out: Path, public_text: str) -> dict[str, Any]:
    """Подпись, схема, sha256 бандлов и .image-versions бандла = image_tag@digest сервиса."""
    data = (out / rf.RELEASE_FILE).read_bytes()
    minisign.verify(
        data,
        (out / rf.SIGNATURE_FILE).read_text(encoding="utf-8"),
        minisign.load_public_key(public_text),
    )
    release = rf.loads(data)
    manifest = GBM.load_manifest(REPO_ROOT / BUILD_MANIFEST)
    for role in rf.ROLES:
        bundle = (out / release["roles"][role]["bundle"]["file"]).read_bytes()
        rf.check_bundle(release, role, bundle)
        check_bundle_image_versions(
            release, role, bundle, tag_digest_map(release, role, manifest)
        )
        check_bundle_image_prefix(release, role, bundle)
    return release


def image_versions_text(
    release: dict[str, Any], role: str, manifest: dict[str, Any], pinned: bool = False
) -> str:
    """Текст `.image-versions.<tag>` роли из релиза (переходный период: compose читает *_TAG как сегодня).

    pinned=True даёт `X_TAG=<тег>@sha256:…` — compose тогда тянет ровно образ релиза.
    """
    services = all_services(manifest)
    lines = [
        f"# {role} image versions — сгенерировано из релиза {release['release']} ({release['git']})",
        "# scripts/build/release.py image-versions; руками не править",
        "",
    ]
    for name, ref in sorted(release["roles"][role]["images"].items()):
        # Образа с постоянным тегом в манифесте сборки нет: переменной *_TAG у него нет тоже.
        var = services.get(name, {}).get("image_versions", False)
        if var is False:
            continue
        value = release["image_tag"] + ("@" + ref.split("@", 1)[1] if pinned else "")
        lines.append(f"{var}={value}")
    return "\n".join(lines) + "\n"


def publish_release_dir(out: Path, registry: Registry, channel_tag: bool = True) -> str:
    """Положить релиз в реестр (`RELEASE_REPO:<release>`) и, если надо, сдвинуть тег канала. Возвращает digest."""
    data = (out / rf.RELEASE_FILE).read_bytes()
    sig = (out / rf.SIGNATURE_FILE).read_bytes()
    release = rf.loads(data)
    blobs = [rf.EMPTY_CONFIG, data, sig] + [
        (out / release["roles"][r]["bundle"]["file"]).read_bytes() for r in rf.ROLES
    ]
    for blob in blobs:
        registry.push_blob(rf.RELEASE_REPO, blob)
    manifest = rf.artifact_manifest(data, sig, release)
    registry.put_manifest(rf.RELEASE_REPO, release["release"], manifest, rf.MT_MANIFEST)
    if channel_tag:
        registry.put_manifest(
            rf.RELEASE_REPO, release["channel"], manifest, rf.MT_MANIFEST
        )
    return rf.oci_digest(manifest)


def _manifest_bytes(registry: Registry, repo: str, ref: str) -> tuple[str, bytes]:
    """(digest, байты манифеста). Байты нужны, чтобы положить тот же манифест под другим тегом.

    `Registry.get_manifest` отдаёт разобранный JSON: его пересборка дала бы другой digest. Запрос идёт тем же
    транспортом, что у Registry; код агента обновления ради этого не меняется.
    """
    response = registry.t.open(
        "GET", f"{registry.base}/v2/{repo}/manifests/{ref}", {"Accept": MANIFEST_ACCEPT}, None
    )
    if response.status != 200:
        raise RegistryError(f"манифест {repo}:{ref}: HTTP {response.status}")
    raw = response.read()
    return "sha256:" + hashlib.sha256(raw).hexdigest(), raw


def _release_under(registry: Registry, ref: str) -> tuple[str, bytes, dict[str, Any]]:
    """(digest манифеста, его байты, release.yaml) релиза под тегом; не релиз — BuildError."""
    digest, raw = _manifest_bytes(registry, rf.RELEASE_REPO, ref)
    try:
        layers = json.loads(raw).get("layers") or []
    except ValueError as exc:
        raise BuildError(f"{rf.RELEASE_REPO}:{ref} — манифест не JSON") from exc
    layer = next((item for item in layers if item.get("mediaType") == rf.MT_RELEASE), None)
    if layer is None:
        raise BuildError(f"{rf.RELEASE_REPO}:{ref} — под этим тегом лежит не релиз")
    body = registry.get_blob(rf.RELEASE_REPO, layer["digest"], max_size=4 * 1024 * 1024)
    return digest, raw, rf.loads(body)


def point_release(registry: Registry, release: str, pointer: str) -> tuple[str, dict[str, Any]]:
    """Поставить ручной указатель на релиз, уже лежащий в реестре. Возвращает (digest, release.yaml).

    Под указатель кладутся те же байты манифеста: digest совпадает с digest самого релиза.
    """
    if pointer not in HELD_POINTERS:
        raise BuildError(
            f"указатель {pointer!r}: руками ставятся только {', '.join(HELD_POINTERS)}; "
            f"указатели каналов ({', '.join(BUILD_CHANNELS)}) двигает сборка"
        )
    digest, raw, body = _release_under(registry, release)
    if body["release"] != release:
        raise BuildError(f"под тегом {release!r} лежит релиз {body['release']!r} — это указатель, а не имя релиза")
    registry.put_manifest(rf.RELEASE_REPO, pointer, raw, rf.MT_MANIFEST)
    return digest, body


def pointer_state(registry: Registry) -> list[tuple[str, dict[str, Any] | None]]:
    """[(указатель, release.yaml или None)] для каналов сборки и ручных указателей."""
    state: list[tuple[str, dict[str, Any] | None]] = []
    for pointer in BUILD_CHANNELS + HELD_POINTERS:
        if not registry.manifest_exists(rf.RELEASE_REPO, pointer):
            state.append((pointer, None))
            continue
        state.append((pointer, _release_under(registry, pointer)[2]))
    return state


# --- CLI ------------------------------------------------------------------------------------------------------


def _external_manifest_digest(image: str) -> str:
    result = subprocess.run(
        ["docker", "buildx", "imagetools", "inspect", "--", image],
        capture_output=True,
        text=True,
        stdin=subprocess.DEVNULL,
        timeout=30,
    )
    if result.returncode:
        raise BuildError(
            f"образ {image!r}: buildx imagetools inspect (exit {result.returncode}): {result.stderr.strip()}"
        )
    # Buildx 0.21 печатает сводку даже с --format '{{.Manifest.Digest}}'.
    # В сводке только корневой Digest стоит без отступа.
    roots = [
        line.removeprefix("Digest:").strip()
        for line in result.stdout.splitlines()
        if line.startswith("Digest:")
    ]
    if len(roots) != 1:
        raise BuildError(
            f"образ {image!r}: ожидалась одна строка Digest верхнего уровня: {len(roots)}"
        )
    return roots[0]


def _resolver(args: argparse.Namespace) -> tuple[Callable[[str], str], Callable[[str], str]]:
    if args.digests:
        table = json.loads(Path(args.digests).read_text(encoding="utf-8"))

        def from_table(tag: str) -> str:
            if tag not in table:
                raise KeyError(tag)
            return table[tag]

        return from_table, from_table
    if not args.resolve_registry:
        raise BuildError("нужен --digests или --resolve-registry")
    reg = Registry(args.resolve_registry)
    repo = images_repository(REPO_ROOT)

    def from_local_registry(tag: str) -> str:
        return reg.manifest_digest(repo, tag)

    # Один сторонний тег должен иметь одинаковый digest во всех ролях этого релиза.
    return from_local_registry, cache(_external_manifest_digest)


def _secret(args: argparse.Namespace) -> str:
    if args.key:
        return Path(args.key).read_text(encoding="utf-8")
    env = os.environ.get("CHUANGONG_SIGNING_KEY")
    if not env:
        raise BuildError("нет ключа: --key или CHUANGONG_SIGNING_KEY")
    return env


def _git_sha(repo_root: Path) -> str:
    return subprocess.run(
        ["git", "-C", str(repo_root), "rev-parse", "--short=7", "HEAD"],
        capture_output=True,
        text=True,
        check=True,
    ).stdout.strip()


def cmd_build(args: argparse.Namespace) -> int:
    resolve, resolve_external = _resolver(args)
    release, bundles = build_release(
        REPO_ROOT,
        args.release,
        args.channel,
        args.git or _git_sha(REPO_ROOT),
        args.image_tag,
        args.docker_tag,
        resolve,
        image_prefix=args.image_prefix or None,
        min_previous=args.min_previous or None,
        resolve_external=resolve_external,
    )
    write_release_dir(Path(args.out), release, bundles)
    print(f"release {release['release']}: {args.out}/{rf.RELEASE_FILE}")
    return 0


def cmd_verify(args: argparse.Namespace) -> int:
    release = verify_release_dir(
        Path(args.dir), Path(args.pubkey).read_text(encoding="utf-8")
    )
    print(
        f"OK: {release['release']} ({release['channel']}, git {release['git']}) — подпись и бандлы сошлись"
    )
    return 0


def cmd_image_versions(args: argparse.Namespace) -> int:
    release = rf.loads((Path(args.dir) / rf.RELEASE_FILE).read_bytes())
    manifest = GBM.load_manifest(REPO_ROOT / BUILD_MANIFEST)
    sys.stdout.write(
        image_versions_text(release, args.role, manifest, pinned=args.pinned)
    )
    return 0


def _parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="release.py", description=__doc__.split("\n\n")[0])
    sub = p.add_subparsers(dest="cmd", required=True)
    b = sub.add_parser("build")
    b.add_argument("--release", required=True)
    b.add_argument("--channel", default="dev")
    b.add_argument(
        "--image-tag", required=True, help="SHA-тег сборки, например dev-b704404"
    )
    b.add_argument(
        "--docker-tag",
        default="dev",
        help="изменяемый тег канала для сервисов без *_TAG",
    )
    b.add_argument(
        "--image-prefix",
        default="",
        help="сверка: имя репозитория образов, как его видит робот; берётся из "
        "SERVICE_IMAGE_PREFIX в docker/<роль>/.env, несовпадение — отказ",
    )
    b.add_argument(
        "--resolve-registry",
        default="",
        help="реестр своих образов (например http://localhost:5000); сторонние через Docker Buildx",
    )
    b.add_argument(
        "--digests", default="", help="JSON {тег: sha256:…} вместо запроса к реестру"
    )
    b.add_argument("--git", default="")
    b.add_argument("--min-previous", default="")
    b.add_argument("--out", required=True)
    s = sub.add_parser("sign")
    s.add_argument("--dir", required=True)
    s.add_argument("--key", default="")
    v = sub.add_parser("verify")
    v.add_argument("--dir", required=True)
    v.add_argument("--pubkey", required=True)
    i = sub.add_parser("image-versions")
    i.add_argument("--dir", required=True)
    i.add_argument("--role", required=True, choices=rf.ROLES)
    i.add_argument("--pinned", action="store_true")
    u = sub.add_parser("publish")
    u.add_argument("--dir", required=True)
    u.add_argument("--registry", required=True)
    u.add_argument("--no-channel-tag", action="store_true")
    t = sub.add_parser("point")
    t.add_argument("--release", required=True, help="имя релиза в реестре, например dev-a2c6e05-1548")
    t.add_argument("--as", dest="pointer", required=True, choices=HELD_POINTERS)
    t.add_argument("--registry", required=True)
    o = sub.add_parser("pointers")
    o.add_argument("--registry", required=True)
    return p


def cmd_point(args: argparse.Namespace) -> int:
    digest, body = point_release(Registry(args.registry), args.release, args.pointer)
    print(f"{args.pointer} → {body['release']} (git {body['git']}, {body['created']}), {digest}")
    return 0


def cmd_pointers(args: argparse.Namespace) -> int:
    for pointer, body in pointer_state(Registry(args.registry)):
        kind = "канал сборки" if pointer in BUILD_CHANNELS else "ручной"
        if body is None:
            print(f"{pointer} ({kind}): нет")
        else:
            print(f"{pointer} ({kind}) → {body['release']} (git {body['git']}, {body['created']})")
    return 0


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    try:
        if args.cmd == "build":
            return cmd_build(args)
        if args.cmd == "sign":
            sign_release_dir(Path(args.dir), _secret(args))
            return 0
        if args.cmd == "verify":
            return cmd_verify(args)
        if args.cmd == "image-versions":
            return cmd_image_versions(args)
        if args.cmd == "point":
            return cmd_point(args)
        if args.cmd == "pointers":
            return cmd_pointers(args)
        print(
            publish_release_dir(
                Path(args.dir),
                Registry(args.registry),
                channel_tag=not args.no_channel_tag,
            )
        )
        return 0
    except (BuildError, rf.ReleaseError, minisign.SignatureError, RegistryError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
