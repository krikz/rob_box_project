#!/usr/bin/env python3
"""Читатель docker/build-manifest.yaml — единственного источника истины
о составе docker-сборки (docs/plans/2026-09-15-service-manifest.md).

Phase 2/3 (план §5), ADR-0159 PR-3: `prepare`-job единого
".github/workflows/L-Build Pi Services.yml" (вход `pi: main|vision|sound`)
вызывает этот скрипт и кладёт JSON в `$GITHUB_OUTPUT`, откуда его читают
wave-job'ы: `strategy.matrix.include: fromJSON(needs.prepare.outputs.waves)[k]`;
`update-image-versions` берёт из него же список `*_TAG`-переменных вместо
ручного перечисления. Состав сборки не хранится в тексте workflow — только в
docker/build-manifest.yaml.

Библиотечные функции (без побочных эффектов, без сети, без git/docker —
это то, что делает модуль тестируемым без CI, план §4.2):

    load_manifest(path)             -> dict, распарсенный и провалидированный
    services_for_pi(manifest, pi)   -> {имя_сервиса: описание}
    for_platform(manifest, services, platform) -> сервисы, которые собираются под платформу:
                                        под платформу робота — без `site_only` (#5848)
    topo_layers(services)           -> [[уровень0], [уровень1], ...] — алгоритм
                                        Кана; уровни = волны сборки
    dependents_of(services, name)   -> [имя, ...] — кто строится поверх сервиса
                                        (прямо и по цепочке), в порядке сборки
    subset_layers(services, only)   -> волны сборки части сервисов Pi (#5511)
    wave_entries(services, ctx)     -> [[элемент matrix, ...], ...] по волнам
    max_wave_count(manifest)        -> сколько wave-job'ов нужно workflow
    image_versions_map(services)    -> {ИМЯ_ПЕРЕМЕННОЙ: имя_сервиса}
    services_with_sources(manifest) -> [(pi, сервис, ИМЯ_ПЕРЕМЕННОЙ, [пути])] —
                                        чьи образы деплой сверяет с чекаутом (#5286)
    build_context(manifest, ...)    -> BuildContext (префиксы реестров,
                                        ros_distro, apt_proxy, docker_tag)
    matrix_entry(name, svc, ...)    -> один элемент matrix: полностью
                                        разрешённые tags/build-args
    msgs_image_ref(manifest, ...)   -> `<local>:msgs-<distro>-<хэш>` общего
                                        образа ROS-сообщений (читает файлы
                                        пакетов с диска)
    base_input_hashes(manifest, ...) -> {база: хэш входов} — Dockerfile и
                                        файлы, которые он копирует (тоже
                                        читает с диска); base_image_entries
                                        кладёт его в тег `<база>-<distro>-in-<хэш>`

CLI:

    gen_build_matrix.py --pi sound --mode waves --docker-tag dev
    gen_build_matrix.py --pi vision --mode tags [--format shell --docker-tag dev]
    gen_build_matrix.py --pi vision --mode services [--format shell]
    gen_build_matrix.py --pi sound --mode dependents --service voice-assistant [--format shell]
    gen_build_matrix.py --pi sound --mode waves --docker-tag dev --only "voice-assistant supervisor"
    gen_build_matrix.py --mode base
    gen_build_matrix.py --mode msgs

Каждый режим печатает JSON в stdout (план §4.2); `--format shell` — построчный
текст для `while read` в bash-шагах workflow.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
from pathlib import Path
from typing import Any, NamedTuple

import yaml

# Валидное имя переменной *_TAG в docker/{main,vision,sound}/.image-versions.* —
# заглавные буквы/цифры/подчёркивания, обязательно оканчивается на _TAG.
_IMAGE_VERSIONS_VAR_RE = re.compile(r"^[A-Z][A-Z0-9_]*_TAG$")

# Корень репо: относительно него лежат src/<пакет> общего образа сообщений.
REPO_ROOT = Path(__file__).resolve().parents[2]


class ManifestError(ValueError):
    """Манифест синтаксически валиден как YAML, но нарушает контракт схемы
    (план §2.2) — цикл в depends_on, рассинхрон base.service/depends_on,
    невалидное имя image_versions и т.п.
    """


# --- загрузка и базовая валидация ---------------------------------------


def load_manifest(path: str | Path) -> dict[str, Any]:
    """Читает и валидирует docker/build-manifest.yaml.

    Валидация здесь — только структурная (инварианты схемы, §2.2/§2.3
    плана), не сверка с реальными workflow — та живёт в guard-тесте
    scripts/ci/tests/test_service_manifest_sync.py.
    """
    p = Path(path)
    with p.open(encoding="utf-8") as fh:
        manifest = yaml.safe_load(fh)

    if not isinstance(manifest, dict) or "pis" not in manifest:
        raise ManifestError(f"{p}: manifest must be a mapping with a 'pis' key")

    _check_unique_service_names(manifest)
    _validate_msgs_image(manifest)
    for pi_name, pi_data in manifest["pis"].items():
        services = (pi_data or {}).get("services") or {}
        _validate_services(pi_name, services)
        # topo_layers сам кидает ManifestError при цикле — валидируем
        # структуру графа зависимостей здесь же, при загрузке, а не только
        # по требованию потребителя waves/topo_layers.
        topo_layers(services)

    return manifest


def _check_unique_service_names(manifest: dict[str, Any]) -> None:
    """Имя сервиса уникально во всём манифесте: из него строятся тег
    (`<имя>-<distro>-<docker_tag>`) и buildcache-ref в ОДНОМ реестре на все Pi.
    """
    seen: set[str] = set()
    for pi_name, pi_data in manifest["pis"].items():
        for name in (pi_data or {}).get("services") or {}:
            if name in seen:
                raise ManifestError(
                    f"pis.{pi_name}.services.{name}: имя сервиса уже занято другим Pi"
                )
            seen.add(name)


def _validate_msgs_image(manifest: dict[str, Any]) -> None:
    """`msgs_image: true` у сервиса требует секцию msgs_image манифеста."""
    users = []
    for pi_name, pi_data in manifest["pis"].items():
        for name, svc in ((pi_data or {}).get("services") or {}).items():
            flag = svc.get("msgs_image", False)
            if not isinstance(flag, bool):
                raise ManifestError(
                    f"pis.{pi_name}.services.{name}: msgs_image={flag!r} — ожидался true/false"
                )
            if flag:
                users.append(f"pis.{pi_name}.services.{name}")
    section = manifest.get("msgs_image")
    if users and not section:
        raise ManifestError(
            f"{', '.join(users)}: msgs_image: true, но секции msgs_image в манифесте нет"
        )
    if section and not (
        section.get("dockerfile")
        and (section.get("base") or {}).get("family")
        and section.get("packages")
    ):
        raise ManifestError("msgs_image: нужны dockerfile, base.family и непустой packages")


def _validate_services(pi_name: str, services: dict[str, Any]) -> None:
    for name, svc in services.items():
        base = svc.get("base")
        depends_on = svc.get("depends_on") or []

        # Инвариант §2.3: если base.service задан, depends_on ОБЯЗАН
        # содержать ровно этот один сервис — иначе два поля разошлись
        # молча (ради чего они вообще разделены, см. план §2.3).
        if isinstance(base, dict) and base.get("service"):
            base_service = base["service"]
            if depends_on != [base_service]:
                raise ManifestError(
                    f"pis.{pi_name}.services.{name}: base.service={base_service!r} "
                    f"requires depends_on == [{base_service!r}], got {depends_on!r}"
                )

        iv = svc.get("image_versions", False)
        if iv is not False and not _IMAGE_VERSIONS_VAR_RE.match(str(iv)):
            raise ManifestError(
                f"pis.{pi_name}.services.{name}: image_versions={iv!r} is not a "
                f"valid *_TAG identifier (expected UPPER_SNAKE_CASE ending in _TAG, "
                f"or false)"
            )

        _validate_sources(pi_name, name, svc)

        # site_only (#5848, ADR-0178 Э3): образ нужен только площадке (консоль quest под linux/amd64),
        # сборка робота его не собирает и не пишет в .image-versions.*.
        site_only = svc.get("site_only", False)
        if not isinstance(site_only, bool):
            raise ManifestError(
                f"pis.{pi_name}.services.{name}: site_only={site_only!r} — ожидалось true или false"
            )
        if site_only and svc.get("image_versions", False) is not False:
            raise ManifestError(
                f"pis.{pi_name}.services.{name}: site_only и image_versions={svc['image_versions']!r} — "
                f"сборка робота этот образ не собирает, пин в .image-versions.* устареет"
            )

        # Зависимость только внутри своего Pi (ADR-0159 PR-3): "L: Build All
        # Services" собирает Pi ПАРАЛЛЕЛЬНО, порядок между Pi не задан — ребро
        # в чужой Pi означало бы сборку FROM старого образа (гонка 09.09.2026,
        # supervisor ← voice-assistant). Такой сервис переезжает к своей базе.
        for dep in depends_on:
            if dep not in services:
                raise ManifestError(
                    f"pis.{pi_name}.services.{name}: depends_on references unknown "
                    f"service {dep!r} (зависимость обязана быть в pis.{pi_name})"
                )
            if not site_only and services[dep].get("site_only", False):
                raise ManifestError(
                    f"pis.{pi_name}.services.{name}: depends_on {dep!r} — образ только площадки "
                    f"(site_only), сборка робота его не собирает"
                )


def _validate_sources(pi_name: str, name: str, svc: dict[str, Any]) -> None:
    """Поле `sources` (#5286): пути репозитория, из которых собирается образ.

    Деплой сверяет их в коммите образа и в выкатываемом чекауте
    (scripts/ci/check_image_sources.py). Коммит образа берётся из пина
    .image-versions.*, поэтому без image_versions сверять не с чем. Существование
    путей на диске здесь не проверяется: загрузка манифеста диск не читает.
    """
    if "sources" not in svc:
        return
    where = f"pis.{pi_name}.services.{name}"
    sources = svc["sources"]
    if not isinstance(sources, list) or not sources:
        raise ManifestError(
            f"{where}: sources={sources!r} — ожидался непустой список путей"
        )
    for path in sources:
        if not isinstance(path, str) or not path.strip():
            raise ManifestError(
                f"{where}: sources содержит {path!r} — ожидался путь от корня репозитория"
            )
        parts = path.split("/")
        if (
            path != path.strip()
            or "\\" in path
            or path.startswith("/")
            or path.endswith("/")
        ):
            raise ManifestError(
                f"{where}: sources содержит {path!r} — путь от корня репозитория через '/', "
                f"без пробелов по краям и без '/' в начале и в конце"
            )
        if any(part in ("", ".", "..") for part in parts):
            raise ManifestError(
                f"{where}: sources содержит {path!r} — без '.', '..' и пустых частей"
            )
    if len(set(sources)) != len(sources):
        raise ManifestError(f"{where}: sources содержит повторы: {sources!r}")
    if svc.get("image_versions", False) is False:
        raise ManifestError(
            f"{where}: sources задан, а image_versions: false — коммит образа берётся из пина "
            f".image-versions.*, без него сверять не с чем"
        )


# --- выборка сервисов -----------------------------------------------------


def services_for_pi(manifest: dict[str, Any], pi: str) -> dict[str, Any]:
    """Возвращает {имя_сервиса: описание} для одного pi (vision|sound|main)."""
    try:
        pi_data = manifest["pis"][pi]
    except KeyError as exc:
        raise ManifestError(
            f"manifest has no pis.{pi} (known: {sorted(manifest.get('pis', {}))})"
        ) from exc
    return dict((pi_data or {}).get("services") or {})


def for_platform(
    manifest: dict[str, Any], services: dict[str, Any], platform: str | None
) -> dict[str, Any]:
    """Сервисы, которые собираются под платформу `platform`.

    Под платформу робота (`defaults.platform`, или `platform` не задана) — все, кроме `site_only`:
    образ консоли quest нужен только площадке (ADR-0178 Э3, #5848), сборка робота тратила на него
    ~5 мин (17.12.2026: 287 с, самый долгий шаг Sound). Под другую платформу (сборка площадки
    `build_site_image.py`, локальная проба `build.py --platform linux/amd64`) — все, как раньше.
    """
    default = (manifest.get("defaults") or {}).get("platform")
    if platform and platform != default:
        return dict(services)
    return {name: svc for name, svc in services.items() if not svc.get("site_only", False)}


def topo_layers(services: dict[str, Any]) -> list[list[str]]:
    """Топологическая сортировка depends_on по уровням (алгоритм Кана).

    Уровень 0 — сервисы без зависимостей, уровень k — сервисы, все
    зависимости которых лежат на уровнях < k. Уровни — это волны сборки
    (вариант A плана §3.3, ADR-0159 PR-3): wave_entries, wave-job'ы workflow.

    Кидает ManifestError, если граф содержит цикл — вместо RecursionError
    или бесконечного цикла (план §4.3, тест-кейс "манифест с циклом").
    """
    remaining = {
        name: list(svc.get("depends_on") or []) for name, svc in services.items()
    }
    layers: list[list[str]] = []
    resolved: set[str] = set()

    while remaining:
        layer = sorted(
            name for name, deps in remaining.items() if all(d in resolved for d in deps)
        )
        if not layer:
            raise ManifestError(f"dependency cycle detected among: {sorted(remaining)}")
        layers.append(layer)
        for name in layer:
            del remaining[name]
        resolved.update(layer)

    return layers


def dependents_of(services: dict[str, Any], name: str) -> list[str]:
    """Сервисы, которые строятся поверх `name`: прямо и по цепочке depends_on.

    Порядок — порядок сборки (волны `topo_layers`). Пример Sound Pi:
    `voice-base` → [`voice-assistant`, `supervisor`], `supervisor` → [].

    Потребитель — "L: Build Single Service" (#5511). Одиночная сборка базы
    без зависимых оставляла их на старой базе: десять сборок `voice-assistant`
    подряд 11–12.12.2026, а `supervisor` (FROM voice-assistant) ехал на робота
    с ядром диалога на пять версий старше.
    """
    if name not in services:
        raise ManifestError(f"unknown service {name!r} (known: {sorted(services)})")
    found: set[str] = set()
    frontier = {name}
    while frontier:
        frontier = {
            other
            for other, svc in services.items()
            if other not in found and frontier & set(svc.get("depends_on") or [])
        }
        found |= frontier
    return [n for layer in topo_layers(services) for n in layer if n in found]


def subset_layers(services: dict[str, Any], only: list[str]) -> list[list[str]]:
    """Волны сборки части сервисов Pi (`--only`).

    Список обязан быть замкнут по зависимым: вместе с сервисом собираются все,
    кто строится поверх него. Иначе зависимый образ останется на старой базе —
    это и есть дефект #5511, поэтому такой список — ManifestError, а не сборка.
    Зависимости ВНЕ списка считаются собранными: их образы уже лежат в реестре.
    Пустые волны не выдаются (пустую matrix GitHub не принимает).
    """
    unknown = sorted(n for n in only if n not in services)
    if unknown:
        raise ManifestError(f"--only: unknown services {unknown} (known: {sorted(services)})")
    wanted = set(only)
    for name in sorted(wanted):
        left_behind = [dep for dep in dependents_of(services, name) if dep not in wanted]
        if left_behind:
            raise ManifestError(
                f"--only: {name} собирается без зависимых {left_behind} — они останутся "
                f"на старой базе; добавьте их в список"
            )
    reduced = {
        name: {"depends_on": [d for d in (services[name].get("depends_on") or []) if d in wanted]}
        for name in services
        if name in wanted
    }
    return topo_layers(reduced)


def image_versions_map(services: dict[str, Any]) -> dict[str, str]:
    """{ИМЯ_ПЕРЕМЕННОЙ: имя_сервиса} для сервисов с image_versions != false.

    Используется вместо ручного перечисления в tag_and_push/verify_in_registry/
    sed (Phase 3, план §5) — здесь, в Phase 1, только как режим CLI --mode tags
    и как источник для guard-теста.
    """
    out: dict[str, str] = {}
    for name, svc in services.items():
        iv = svc.get("image_versions", False)
        if iv is not False:
            out[str(iv)] = name
    return out


def services_with_sources(
    manifest: dict[str, Any]
) -> list[tuple[str, str, str, list[str]]]:
    """[(pi, сервис, ИМЯ_ПЕРЕМЕННОЙ, [пути])] для сервисов с полем `sources` (#5286).

    Порядок — как в манифесте. Потребитель — scripts/ci/check_image_sources.py.
    """
    out: list[tuple[str, str, str, list[str]]] = []
    for pi_name, pi_data in manifest["pis"].items():
        for name, svc in ((pi_data or {}).get("services") or {}).items():
            if "sources" in svc:
                out.append(
                    (pi_name, name, str(svc["image_versions"]), list(svc["sources"]))
                )
    return out


# --- разрешение манифеста в параметры сборки (Phase 2) --------------------
#
# Всё, что ниже, превращает декларативные поля манифеста в ТЕ ЖЕ САМЫЕ
# строки, которые до Phase 2 были записаны руками в каждом build-* job'е
# (tags:/build-args: композит-экшена ./.github/actions/l-build-service).
# Формулы выведены построчной сверкой с кодом обоих workflow на коммите
# 8740ea5ba — см. отчёт Phase 2 и tests/unit/test_workflow_refactor_acceptance.py.


class BuildContext(NamedTuple):
    """Параметры, общие для всех сервисов одного прогона."""

    image_prefix: str  # env.IMAGE_PREFIX   (ghcr.io/krikz/rob_box)
    local_prefix: str  # env.LOCAL_PREFIX   (localhost:5000/krikz/rob_box)
    base_registry: str  # localhost:5000/krikz/rob_box_base
    ros_distro: str  # env.ROS_DISTRO     (lyrical)
    apt_proxy: str  # http://host.docker.internal:3142
    docker_tag: str  # needs.prepare.outputs.docker_tag (dev|test|latest|local)
    msgs_image: str = ""  # msgs_image_ref(): общий образ ROS-сообщений
    arch_suffix: str = ""  # arch_suffix(): "" для платформы робота, "-amd64" для linux/amd64


def arch_suffix(manifest: dict[str, Any], platform: str | None) -> str:
    """Хвост тегов для платформы сборки: "" — платформа робота, иначе `-<arch>`.

    Платформа робота — `defaults.platform` манифеста (linux/arm64). Её образы лежат
    в реестре под тегами без хвоста, и деплой робота читает именно их. Та же цель,
    собранная под другую платформу (#5573: `quest` под linux/amd64 для площадки),
    получает хвост у КАЖДОГО тега и у каждой ссылки на нашу базу: иначе сборка
    положила бы образ под имя образа робота и перезаписала его.
    """
    default = (manifest.get("defaults") or {}).get("platform")
    if not platform or platform == default:
        return ""
    if not re.fullmatch(r"linux/[a-z0-9]+", platform):
        raise ManifestError(f"--platform {platform!r}: нужен вид linux/<arch>, например linux/amd64")
    return "-" + platform.split("/", 1)[1]


def build_context(
    manifest: dict[str, Any],
    *,
    docker_tag: str,
    image_prefix: str | None = None,
    local_prefix: str | None = None,
    ros_distro: str | None = None,
    repo_root: str | Path = REPO_ROOT,
    platform: str | None = None,
) -> BuildContext:
    """Собирает BuildContext из defaults манифеста, с переопределением из CLI.

    Переопределение нужно потому, что источник истины для префиксов в
    рантайме — `env:` самого workflow (IMAGE_PREFIX/LOCAL_PREFIX/ROS_DISTRO).
    Guard-тест (scripts/ci/tests/test_service_manifest_sync.py) отдельно
    проверяет, что эти env совпадают с defaults манифеста — так два
    источника не разойдутся молча.
    """
    defaults = manifest.get("defaults") or {}
    registry = defaults.get("registry") or {}
    local = local_prefix or registry["local"]
    distro = ros_distro or defaults["ros_distro"]
    suffix = arch_suffix(manifest, platform)
    return BuildContext(
        image_prefix=image_prefix or registry["ghcr"],
        local_prefix=local,
        base_registry=defaults["base_registry"],
        ros_distro=distro,
        apt_proxy=defaults["apt_proxy"],
        docker_tag=docker_tag,
        msgs_image=msgs_image_ref(
            manifest, local_prefix=local, ros_distro=distro, repo_root=repo_root, suffix=suffix
        ),
        arch_suffix=suffix,
    )


# --- общий образ ROS-сообщений --------------------------------------------
#
# src/rob_box_*_msgs компилируются ОДИН раз за прогон (docker/msgs/Dockerfile,
# ".github/workflows/L-Build Msgs Image.yml"), сервисы берут готовый
# /ws/install через COPY --from=${MSGS_IMAGE}. Тег зависит только от того, что
# реально входит в образ, поэтому одинаков во всех job'ах прогона и между
# прогонами без правок .msg — по нему сборка и решает, нужна ли она.


def _msgs_base_image(manifest: dict[str, Any], ros_distro: str, suffix: str = "") -> str:
    defaults = manifest.get("defaults") or {}
    family = manifest["msgs_image"]["base"]["family"]
    return f"{defaults['base_registry']}:{family}-{ros_distro}{suffix}"


def msgs_image_ref(
    manifest: dict[str, Any],
    *,
    local_prefix: str,
    ros_distro: str,
    repo_root: str | Path = REPO_ROOT,
    suffix: str = "",
) -> str:
    """`<local_prefix>:msgs-<ros_distro>-<хэш12>`; "" — секции msgs_image нет.

    `suffix` — хвост платформы (`arch_suffix`): он входит и в ссылку на базу, и в
    сам тег. Для платформы робота хвост пуст, и тег тот же, что был до #5573.

    Хэш sha256 — по ссылке на базу, Dockerfile и всем файлам src/<пакет>:
    относительный путь + содержимое, CRLF → LF (чекаут на Windows и в CI
    обязан давать один и тот же тег). Пересборка самой базы тег не меняет:
    ABI ROS humble внутри дистрибутива стабилен.
    """
    section = manifest.get("msgs_image")
    if not section:
        return ""
    root = Path(repo_root)
    files = [root / section["dockerfile"]]
    for pkg in section["packages"]:
        pkg_dir = root / "src" / pkg
        if not pkg_dir.is_dir():
            raise ManifestError(f"msgs_image.packages: нет каталога {pkg_dir}")
        files += [
            f
            for f in pkg_dir.rglob("*")
            if f.is_file() and "__pycache__" not in f.parts
        ]
    digest = hashlib.sha256(_msgs_base_image(manifest, ros_distro, suffix).encode() + b"\0")
    for rel, f in sorted((f.relative_to(root).as_posix(), f) for f in files):
        digest.update(rel.encode() + b"\0")
        digest.update(f.read_bytes().replace(b"\r\n", b"\n") + b"\0")
    return f"{local_prefix}:msgs-{ros_distro}-{digest.hexdigest()[:12]}{suffix}"


def msgs_image_entry(manifest: dict[str, Any], ctx: BuildContext) -> dict[str, str]:
    """Элемент сборки общего образа — набор ключей как у `matrix_entry`
    (+ `image`), чтобы композит и scripts/build/build.py звали его так же."""
    section = manifest.get("msgs_image")
    if not section:
        raise ManifestError("manifest has no msgs_image")
    build_args = [
        f"BASE_IMAGE={_msgs_base_image(manifest, ctx.ros_distro, ctx.arch_suffix)}",
        f"APT_PROXY={ctx.apt_proxy}",
    ]
    return {
        "name": "msgs",
        "image": ctx.msgs_image,
        "dockerfile": section["dockerfile"],
        "build_context": section.get("build_context", "."),
        "tags": ctx.msgs_image,
        "build_args": "\n".join(build_args),
        "submodule_sha": "",
        "source_hash_arg": "",
        "source_hash_spec": "",
        "pre_build": "",
        "depends_on": "",
    }


def tag_basename(name: str, svc: dict[str, Any], ctx: BuildContext) -> str:
    """`<service>-<ros_distro>-<docker_tag>` или `<service>-<docker_tag>`.

    Второй вариант — только supercollider (`tag.ros_distro: false`,
    "tag naming is inconsistent" в коде workflow).
    """
    if (svc.get("tag") or {}).get("ros_distro", True):
        return f"{name}-{ctx.ros_distro}-{ctx.docker_tag}{ctx.arch_suffix}"
    return f"{name}-{ctx.docker_tag}{ctx.arch_suffix}"


def _base_image(svc: dict[str, Any], services: dict[str, Any], ctx: BuildContext):
    """BASE_IMAGE build-arg или None (сервис без базового образа)."""
    base = svc.get("base")
    if not base:
        return None
    if base.get("family"):
        return f"{ctx.base_registry}:{base['family']}-{ctx.ros_distro}{ctx.arch_suffix}"
    dep = base["service"]
    return f"{ctx.local_prefix}:{tag_basename(dep, services[dep], ctx)}"


def _source_hash_spec(svc: dict[str, Any]) -> str:
    """Спецификация для generic-шага "Compute source hash" в workflow.

    Одна строка на группу манифеста: `<пути через пробел>\\t<шаблоны find>`.
    Расширение вида ".py" превращается в шаблон "*.py", имя файла
    ("package.xml", "CMakeLists.txt") остаётся литералом — ровно так же,
    как это было написано руками в `find ... \\( -name ... \\)` каждого job'а.
    """
    source_hash = svc.get("source_hash")
    if not source_hash:
        return ""
    lines = []
    for group in source_hash["groups"]:
        patterns = [
            f"*{ext}" if ext.startswith(".") else ext for ext in group["extensions"]
        ]
        lines.append(" ".join(group["paths"]) + "\t" + " ".join(patterns))
    return "\n".join(lines)


def matrix_entry(name: str, services: dict[str, Any], ctx: BuildContext) -> dict[str, str]:
    """Один элемент matrix — полностью разрешённые параметры сборки сервиса.

    Набор ключей ОДИНАКОВ для всех сервисов (пустая строка там, где
    свойства нет): шаблон job'а в workflow один на всех, а `matrix.<key>`
    для отсутствующего ключа дал бы пустую строку неявно — лучше явно.
    """
    svc = services[name]
    basename = tag_basename(name, svc, ctx)

    build_args = []
    base_image = _base_image(svc, services, ctx)
    if base_image:
        build_args.append(f"BASE_IMAGE={base_image}")
    build_args.append(f"APT_PROXY={ctx.apt_proxy}")
    for key in sorted(svc.get("build_args") or {}):
        build_args.append(f"{key}={svc['build_args'][key]}")
    if svc.get("msgs_image"):
        build_args.append(f"MSGS_IMAGE={ctx.msgs_image}")

    return {
        "name": name,
        "dockerfile": svc["dockerfile"],
        "build_context": svc["build_context"],
        "tags": f"{ctx.image_prefix}:{basename}\n{ctx.local_prefix}:{basename}",
        "build_args": "\n".join(build_args),
        "submodule_sha": svc.get("submodule_sha", "") or "",
        "source_hash_arg": (svc.get("source_hash") or {}).get("arg", "") or "",
        "source_hash_spec": _source_hash_spec(svc),
        "pre_build": svc.get("pre_build", "") or "",
        "depends_on": " ".join(svc.get("depends_on") or []),
        # Образ, который сервис ждёт в registry перед сборкой ("" — не ждёт).
        "msgs_image": ctx.msgs_image if svc.get("msgs_image") else "",
    }


def wave_entries(
    services: dict[str, Any], ctx: BuildContext, only: list[str] | None = None
) -> list[list[dict[str, str]]]:
    """Волны сборки одного Pi: `topo_layers` → элементы matrix (ADR-0159 PR-3).

    Волна k — сервисы, все зависимости которых собраны в волнах < k. Единый
    "L-Build Pi Services.yml" держит по matrix-job'у на волну (`build`,
    `build-wave-1`, …) и вешает волну k на волну k-1 через `needs:` — список
    сервисов в workflow не нужен, ни одного имени сервиса там нет.

    Цена против прежних именованных job'ов (план §3.3, вариант A): волна ждёт
    ВСЮ предыдущую волну, а не только свою зависимость — `voice-assistant`
    ждёт и `supercollider`, хотя наследует только `voice-base`.

    `only` — собрать часть сервисов (`subset_layers`); параметры каждого
    элемента те же, что в полной сборке: базу по `base.service` он берёт
    из полного описания Pi.
    """
    layers = subset_layers(services, only) if only else topo_layers(services)
    return [[matrix_entry(name, services, ctx) for name in layer] for layer in layers]


def max_wave_count(manifest: dict[str, Any]) -> int:
    """Сколько волн нужно самому глубокому Pi — столько wave-job'ов обязан
    держать workflow (guard scripts/ci/tests/test_service_manifest_sync.py)."""
    return max(
        len(topo_layers(services_for_pi(manifest, pi))) for pi in manifest["pis"]
    )


# --- базовые образы: хеш входов -------------------------------------------
#
# Повтор сборки базы при всех слоях из кеша давал НОВЫЙ digest: у шага без
# слоя в истории образа плывёт время (history[].created, прогон 50661414856:
# ros2-zenoh и pcl — 01:02:56.9934 против .9906, слои и config те же). Новый
# digest базы ломает кеш FROM у сервисов, и следующий «Build All»
# пересобирает с нуля всё, что на ней стоит. Поэтому база, как образ
# сообщений, получает тег по хешу своих входов: `<имя>-<distro>-in-<хеш12>`.
# Такой тег уже в реестре — job базы не собирает её, а переводит на него
# плавающие теги (scripts/ci/point_base_tags.py).
#
# Входы — Dockerfile, файлы, которые он копирует из контекста сборки
# (COPY/ADD), и хеши баз из depends_on (pcl FROM ros2-zenoh). APT_PROXY не
# входит: прокси не меняет того, что ставится. Образ из FROM по плавающему
# тегу (ros:lyrical-ros-base) тоже не входит: новый upstream база берёт
# правкой входов или force_rebuild, а не сама при любом запуске.

_BASE_INPUTS_VERSION = "rob_box base inputs v1"
_URL_SOURCE = re.compile(r"^(?:[a-z][a-z0-9+.-]*://|git@)")
_HEREDOC = re.compile(r"<<-?\s*[\"']?([A-Za-z_][A-Za-z0-9_]*)[\"']?")
_COPY_FLAGS = re.compile(r"^((?:--\S+\s+)*)(.*)$", re.S)


def dockerfile_instructions(text: str) -> list[tuple[str, str]]:
    """[(ИНСТРУКЦИЯ, аргументы)]: строки-продолжения склеены, комментарии и
    тела heredoc выброшены — как их читает сам Docker."""
    instructions: list[tuple[str, str]] = []
    pending = ""
    heredoc_end: list[str] = []
    for raw in text.replace("\r\n", "\n").split("\n"):
        if heredoc_end:
            if raw.strip() == heredoc_end[0]:
                heredoc_end.pop(0)
            continue
        stripped = raw.strip()
        if stripped.startswith("#") or (not stripped and not pending):
            continue
        if stripped.endswith("\\"):
            pending += stripped[:-1] + " "
            continue
        logical = (pending + stripped).strip()
        pending = ""
        if not logical:
            continue
        keyword, _, rest = logical.partition(" ")
        instructions.append((keyword.upper(), rest.strip()))
        if keyword.upper() in ("RUN", "COPY", "ADD"):  # heredoc Docker понимает только у них
            heredoc_end = _HEREDOC.findall(rest)
    if pending.strip():
        keyword, _, rest = pending.strip().partition(" ")
        instructions.append((keyword.upper(), rest.strip()))
    return instructions


def dockerfile_context_sources(text: str, where: str = "Dockerfile") -> list[str]:
    """Пути в контексте сборки, которые Dockerfile копирует (COPY/ADD без
    --from) или монтирует в RUN (--mount=type=bind без from=).

    Источник с переменной (`$`) не раскрываем — ManifestError: хеш входов
    базы молча пропустил бы такой файл. URL у ADD и heredoc — часть текста
    самого Dockerfile, путей в контексте у них нет.
    """
    sources: list[str] = []
    for keyword, args in dockerfile_instructions(text):
        if keyword in ("COPY", "ADD"):
            flags_part, paths = _COPY_FLAGS.match(args).groups()
            if any(flag.startswith("--from=") for flag in flags_part.split()):
                continue  # из другой стадии или образа, не из контекста
            tokens = json.loads(paths) if paths.startswith("[") else paths.split()
            if len(tokens) < 2:
                raise ManifestError(f"{where}: {keyword} {args!r} — нет источника или назначения")
            candidates = tokens[:-1]
        elif keyword == "RUN":
            candidates = []
            for token in args.split():
                if not token.startswith("--mount="):
                    continue
                options = dict(
                    item.split("=", 1) if "=" in item else (item, "")
                    for item in token[len("--mount="):].split(",")
                )
                if options.get("type", "bind") == "bind" and "from" not in options:
                    candidates.append(options.get("source") or options.get("src") or ".")
        else:
            continue
        for source in candidates:
            if source.startswith("<<") or _URL_SOURCE.match(source):
                continue
            if "$" in source:
                raise ManifestError(
                    f"{where}: {keyword} {source!r} — переменная в пути; хеш входов базы её не раскрывает"
                )
            sources.append(source)
    return sources


def _context_files(context: Path, source: str, where: str) -> list[Path]:
    pattern = source.lstrip("/") or "."
    if any(ch in pattern for ch in "*?["):
        matches = sorted(context.glob(pattern))
    else:
        matches = [context / pattern]
    files: list[Path] = []
    for match in matches:
        if match.is_dir():
            files += [f for f in match.rglob("*") if f.is_file() and "__pycache__" not in f.parts]
        elif match.is_file():
            files.append(match)
    if not files:
        raise ManifestError(f"{where}: {source!r} — в контексте сборки {context} такого нет")
    return files


def base_input_hashes(
    manifest: dict[str, Any],
    *,
    ros_distro: str | None = None,
    platform: str | None = None,
    repo_root: str | Path = REPO_ROOT,
) -> dict[str, str]:
    """{имя базы: хеш12 её входов} (см. блок выше). Читает файлы с диска.

    Хеш sha256 — по имени, дистрибутиву и хвосту платформы, хешам баз из
    depends_on, Dockerfile и файлам из контекста, которые он копирует:
    относительный путь + содержимое, CRLF → LF (чекаут на Windows и в CI
    обязан давать один и тот же тег).
    """
    defaults = manifest.get("defaults") or {}
    section = manifest.get("base_images") or {}
    images = section.get("images") or {}
    distro = ros_distro or defaults["ros_distro"]
    suffix = arch_suffix(manifest, platform)
    default_context = section.get("build_context", "docker/base")
    root = Path(repo_root)
    hashes: dict[str, str] = {}

    def visit(name: str, chain: tuple[str, ...]) -> str:
        if name in hashes:
            return hashes[name]
        if name in chain:
            raise ManifestError(f"base_images: цикл в depends_on: {' -> '.join(chain + (name,))}")
        image = images[name]
        deps = [(dep, visit(dep, chain + (name,))) for dep in image.get("depends_on") or []]
        dockerfile = root / image["dockerfile"]
        context = root / image.get("build_context", default_context)
        where = image["dockerfile"]
        files = {dockerfile}
        for source in dockerfile_context_sources(dockerfile.read_text(encoding="utf-8"), where):
            files.update(_context_files(context, source, where))
        digest = hashlib.sha256()
        for part in (_BASE_INPUTS_VERSION, name, distro, suffix, *(f"{d}={h}" for d, h in deps)):
            digest.update(part.encode() + b"\0")
        for rel, path in sorted((f.relative_to(root).as_posix(), f) for f in files):
            digest.update(rel.encode() + b"\0")
            digest.update(path.read_bytes().replace(b"\r\n", b"\n") + b"\0")
        hashes[name] = digest.hexdigest()[:12]
        return hashes[name]

    for name in images:
        visit(name, ())
    return hashes


def base_image_entries(
    manifest: dict[str, Any],
    *,
    ros_distro: str | None = None,
    platform: str | None = None,
    repo_root: str | Path = REPO_ROOT,
) -> dict[str, list[dict[str, str]]]:
    """Базовые образы (секция `base_images`) — {имя: [элемент]}.

    В "L-Build Base Images.yml" по именованному job'у на образ (pcl `needs:` ros2-zenoh), а каждый job
    берёт свой элемент по ИМЕНИ. Набор ключей — как у `matrix_entry`, чтобы
    композит и scripts/build/build.sh звались одинаково для базы и сервиса,
    плюс `image` — тег по хешу входов (`<local>:<имя>-<distro>-in-<хеш12>`, он
    же последний в `tags`) и `floating_tags` — теги локального реестра, которые
    job переводит на `image`, когда сборка не нужна.
    """
    defaults = manifest.get("defaults") or {}
    section = manifest.get("base_images") or {}
    images = section.get("images") or {}
    if not images:
        raise ManifestError("manifest has no base_images.images")
    distro = ros_distro or defaults["ros_distro"]
    suffix = arch_suffix(manifest, platform)
    ghcr = section["registry"]["ghcr"]
    local = defaults["base_registry"]
    apt_proxy = defaults["apt_proxy"]
    context = section.get("build_context", "docker/base")

    for name, img in images.items():
        for dep in img.get("depends_on") or []:
            if dep not in images:
                raise ManifestError(
                    f"base_images.images.{name}: depends_on references unknown image {dep!r}"
                )
    hashes = base_input_hashes(manifest, ros_distro=distro, platform=platform, repo_root=repo_root)

    result: dict[str, list[dict[str, str]]] = {}
    for name, img in images.items():
        depends_on = img.get("depends_on") or []
        build_args = [f"BASE_IMAGE={local}:{dep}-{distro}-latest{suffix}" for dep in depends_on]
        build_args.append(f"APT_PROXY={apt_proxy}")
        floating = [
            f"{local}:{name}-{distro}-latest{suffix}",
            f"{local}:{name}-{distro}{suffix}",
        ]
        image = f"{local}:{name}-{distro}-in-{hashes[name]}{suffix}"
        result[name] = [
            {
                "name": name,
                "image": image,
                "dockerfile": img["dockerfile"],
                "build_context": img.get("build_context", context),
                "tags": "\n".join([f"{ghcr}:{name}-{distro}-latest{suffix}", *floating, image]),
                "floating_tags": "\n".join(floating),
                "build_args": "\n".join(build_args),
                "submodule_sha": "",
                "source_hash_arg": "",
                "source_hash_spec": "",
                "pre_build": "",
                "depends_on": " ".join(depends_on),
            }
        ]
    return result


def image_versions_tags(
    services: dict[str, Any], ctx: BuildContext, only: list[str] | None = None
) -> list[tuple[str, str]]:
    """[(ИМЯ_ПЕРЕМЕННОЙ, `<service>-<ros_distro>-<docker_tag>`), ...].

    Потребитель — update-image-versions (Phase 3): tag_and_push,
    verify_in_registry и sed по .image-versions.* перестают перечислять
    сервисы руками и идут по этому списку. `only` — теги только собранных
    сервисов: остальные поля .image-versions.* частичная сборка не трогает.
    """
    out = []
    for var, name in sorted(image_versions_map(services).items()):
        if only and name not in only:
            continue
        out.append((var, tag_basename(name, services[name], ctx)))
    return out


# --- CLI --------------------------------------------------------------


def _build_cli() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Читает docker/build-manifest.yaml и печатает JSON для одного "
            "из режимов CI-генерации (план §4.2). Phase 1: только read-only, "
            "ничего не пишет обратно в workflow-файлы."
        )
    )
    parser.add_argument(
        "--manifest",
        default="docker/build-manifest.yaml",
        help="Путь к манифесту (по умолчанию docker/build-manifest.yaml)",
    )
    parser.add_argument(
        "--pi",
        required=False,  # обязателен для всех режимов, кроме base (проверка в main)
        choices=["vision", "sound", "main"],
        help="Для какого Pi генерировать вывод",
    )
    parser.add_argument(
        "--mode",
        required=True,
        choices=["waves", "tags", "services", "dependents", "base", "msgs"],
        help=(
            "waves — [[элемент, ...], ...] по волнам сборки Pi: волна k — "
            "strategy.matrix.include wave-job'а k; "
            "tags — {ИМЯ_ПЕРЕМЕННОЙ: имя_сервиса} для .image-versions.* "
            "(с --format shell — строки `ПЕРЕМЕННАЯ <tag>`); "
            "services — все сервисы Pi (для сводки в summary-job'е); "
            "dependents — кто строится поверх --service (#5511); "
            "base — {имя: [элемент]} базовых образов (секция base_images, "
            "--pi не нужен); "
            "msgs — элемент сборки общего образа ROS-сообщений (секция "
            "msgs_image, --pi не нужен)"
        ),
    )
    parser.add_argument(
        "--docker-tag",
        default=None,
        help=(
            "needs.prepare.outputs.docker_tag (dev|test|latest|local). "
            "Обязателен для --mode waves и для --mode tags "
            "--format shell — без него теги невозможно разрешить."
        ),
    )
    parser.add_argument(
        "--ros-distro",
        default=None,
        help="env.ROS_DISTRO workflow'а (по умолчанию — defaults.ros_distro манифеста)",
    )
    parser.add_argument(
        "--image-prefix",
        default=None,
        help="env.IMAGE_PREFIX workflow'а (по умолчанию — defaults.registry.ghcr)",
    )
    parser.add_argument(
        "--local-prefix",
        default=None,
        help="env.LOCAL_PREFIX workflow'а (по умолчанию — defaults.registry.local)",
    )
    parser.add_argument(
        "--format",
        default="json",
        choices=["json", "shell"],
        help=(
            "json (по умолчанию) — JSON в одну строку для fromJSON(); "
            "shell — построчный текст для `while read` в bash-шагах "
            "(режимы tags, services и dependents)"
        ),
    )
    parser.add_argument(
        "--only",
        default="",
        help=(
            "Собрать часть сервисов Pi: имена через пробел или запятую (режимы "
            "waves, tags, services). Список обязан включать всех, кто строится "
            "поверх названных сервисов. Пусто — все сервисы Pi."
        ),
    )
    parser.add_argument(
        "--service",
        default=None,
        help="Сервис для --mode dependents",
    )
    parser.add_argument(
        "--platform",
        default=None,
        help=(
            "Платформа сборки (linux/arm64, linux/amd64). Не равна defaults.platform "
            "манифеста — теги и ссылки на наши базы получают хвост -<arch> (#5573). "
            "Не задана или равна — теги робота, без хвоста."
        ),
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = _build_cli().parse_args(argv)
    try:
        manifest = load_manifest(args.manifest)
        # docker/build-manifest.yaml → корень репо, от него src/<пакет> msgs.
        repo_root = Path(args.manifest).resolve().parents[1]
        if args.mode == "base":
            # Базовые образы не привязаны к Pi и не несут docker_tag.
            bases = base_image_entries(
                manifest, ros_distro=args.ros_distro, platform=args.platform, repo_root=repo_root
            )
            print(json.dumps(bases, ensure_ascii=False))
            return 0
        if args.mode == "msgs":
            # Общий образ сообщений тоже вне Pi; тег — хэш, не docker_tag.
            ctx = build_context(
                manifest,
                docker_tag="",
                local_prefix=args.local_prefix,
                ros_distro=args.ros_distro,
                repo_root=repo_root,
                platform=args.platform,
            )
            print(json.dumps(msgs_image_entry(manifest, ctx), ensure_ascii=False))
            return 0
        if not args.pi:
            raise ManifestError(f"--mode {args.mode} requires --pi")
        services = for_platform(manifest, services_for_pi(manifest, args.pi), args.platform)
        only = [name for name in re.split(r"[\s,]+", args.only) if name]

        if args.mode == "dependents":
            if not args.service:
                raise ManifestError("--mode dependents requires --service")
            if only:
                raise ManifestError("--mode dependents не принимает --only")
            names = dependents_of(services, args.service)
            print(" ".join(names) if args.format == "shell" else json.dumps(names))
            return 0
        if only:
            # Проверка списка одна на все режимы: tags и services не должны
            # принять список, который waves отклонит.
            subset_layers(services, only)

        needs_tag = args.mode == "waves" or (
            args.mode == "tags" and args.format == "shell"
        )
        if needs_tag and not args.docker_tag:
            raise ManifestError(f"--mode {args.mode} requires --docker-tag")

        if needs_tag:
            ctx = build_context(
                manifest,
                docker_tag=args.docker_tag,
                image_prefix=args.image_prefix,
                local_prefix=args.local_prefix,
                ros_distro=args.ros_distro,
                repo_root=repo_root,
                platform=args.platform,
            )

        if args.mode == "waves":
            result: Any = wave_entries(services, ctx, only)
        elif args.mode == "services":
            result = sorted(only) if only else sorted(services)
        else:  # tags
            result = (
                image_versions_tags(services, ctx, only)
                if args.format == "shell"
                else {
                    var: name
                    for var, name in image_versions_map(services).items()
                    if not only or name in only
                }
            )
    except (ManifestError, KeyError) as exc:
        print(f"::error::gen_build_matrix: {exc}", file=sys.stderr)
        return 1

    if args.format == "shell":
        if args.mode == "services":
            print(" ".join(result))
        elif args.mode == "tags":
            for var, tag in result:
                print(f"{var} {tag}")
        else:
            print(
                f"::error::gen_build_matrix: --format shell не поддержан для "
                f"--mode {args.mode}",
                file=sys.stderr,
            )
            return 1
        return 0

    print(json.dumps(result, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
