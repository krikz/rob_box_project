#!/usr/bin/env python3
"""Перевести плавающие теги базового образа на образ по хешу входов — без пересборки.

    point_base_tags.py --image localhost:5000/krikz/rob_box_base:ros2-zenoh-lyrical-in-0123456789ab \\
        localhost:5000/krikz/rob_box_base:ros2-zenoh-lyrical-latest \\
        localhost:5000/krikz/rob_box_base:ros2-zenoh-lyrical

Зовёт job базы в ".github/workflows/L-Build Base Images.yml", когда тег входов
(`<база>-<distro>-in-<хеш12>`, scripts/ci/gen_build_matrix.py) уже лежит в
реестре и сборка не нужна. Повтор сборки при всех слоях из кеша давал новый
digest (время в истории образа плывёт, прогон 50661414856), и сервисы теряли
кеш FROM. Теперь база не собирается, а плавающие теги смотрят на образ своих
входов: после отката правки базы они вернутся на прежний образ, а не останутся
на новом.

Под плавающий тег кладутся те же байты манифеста, что у тега входов: digest
совпадает, слои не копируются (тот же репозиторий реестра). Тег, который уже
смотрит туда, не трогается. Каждая смена — строкой «было → стало».

Коды возврата: 0 — теги смотрят на образ входов; 1 — образа входов нет,
реестр не ответил или теги из другого репозитория.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "host" / "chuangong"))

from chuangong.registry import MANIFEST_ACCEPT, Registry, RegistryError  # noqa: E402


class PointError(RuntimeError):
    """Перевести теги нельзя: вызов неверен или реестр ответил не так."""


def split_ref(ref: str) -> tuple[str, str, str]:
    """`host:port/repo/name:tag` → (host:port, repo/name, tag)."""
    host, sep, rest = ref.partition("/")
    repo, colon, tag = rest.rpartition(":")
    if not sep or not colon or not repo or not tag or "@" in ref:
        raise PointError(f"{ref!r}: нужна ссылка вида <реестр>/<репозиторий>:<тег>")
    return host, repo, tag


def _digest(registry: Registry, repo: str, tag: str) -> str | None:
    """digest манифеста под тегом; None — тега нет."""
    response = registry.t.open(
        "GET", f"{registry.base}/v2/{repo}/manifests/{tag}", {"Accept": MANIFEST_ACCEPT}, None
    )
    if response.status == 404:
        return None
    if response.status != 200:
        raise PointError(f"{repo}:{tag}: реестр ответил HTTP {response.status}")
    return "sha256:" + hashlib.sha256(response.read()).hexdigest()


def point(registry: Registry, image: str, tags: list[str]) -> list[str]:
    """Положить манифест `image` под каждый из `tags`. Возвращает строки для журнала."""
    host, repo, source_tag = split_ref(image)
    targets = []
    for ref in tags:
        other_host, other_repo, tag = split_ref(ref)
        if (other_host, other_repo) != (host, repo):
            raise PointError(f"{ref}: другой репозиторий, чем у {image} — манифест туда не переложить")
        targets.append(tag)

    response = registry.t.open(
        "GET", f"{registry.base}/v2/{repo}/manifests/{source_tag}", {"Accept": MANIFEST_ACCEPT}, None
    )
    if response.status == 404:
        raise PointError(f"{image}: образа входов нет в реестре")
    if response.status != 200:
        raise PointError(f"{image}: реестр ответил HTTP {response.status}")
    raw = response.read()
    media_type = response.headers.get("content-type") or json.loads(raw).get("mediaType")
    if not media_type:
        raise PointError(f"{image}: реестр не назвал тип манифеста")
    digest = "sha256:" + hashlib.sha256(raw).hexdigest()

    lines = []
    for tag in targets:
        before = _digest(registry, repo, tag)
        if before == digest:
            lines.append(f"{repo}:{tag}: уже {digest}")
            continue
        registry.put_manifest(repo, tag, raw, media_type)
        after = _digest(registry, repo, tag)
        if after != digest:
            raise PointError(f"{repo}:{tag}: после записи {after}, а нужен {digest}")
        lines.append(f"{repo}:{tag}: было {before or 'нет'}, стало {digest}")
    return lines


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    parser.add_argument("--image", required=True, help="Образ по хешу входов: <реестр>/<репозиторий>:<тег>")
    parser.add_argument("tags", nargs="+", help="Плавающие теги того же репозитория")
    parser.add_argument(
        "--registry-url",
        default=None,
        help="Адрес реестра для запросов (по умолчанию http://<реестр из --image>)",
    )
    args = parser.parse_args(argv)
    try:
        host = split_ref(args.image)[0]
        registry = Registry(args.registry_url or f"http://{host}")
        for line in point(registry, args.image, args.tags):
            print(line)
    except (PointError, RegistryError) as exc:
        print(f"::error::point_base_tags: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
