#!/usr/bin/env python3
"""Локальная сборка docker-образов rob_box ТЕМ ЖЕ путём, что и CI.

Единый подход (run 36351952819 — разбор, почему он нужен):

    docker/build-manifest.yaml          ← что собирать (сервисы + базы)
      └─ scripts/ci/gen_build_matrix.py ← теги / build-args / хуки
           └─ scripts/build/buildx_build.sh ← как собирать (buildx, билдер,
                                               host-gateway, кеш, push)

CI (L-Build Base Images / Main Pi / Vision Pi / Single Service) идёт по этой
же цепочке через composite ./.github/actions/l-build-service, который только
переводит inputs в BUILD_* и зовёт buildx_build.sh. Этот скрипт делает то же
самое без GitHub Actions: те же данные, тот же движок, та же семантика
source_hash / submodule_sha / pre_build.

Примеры:

    scripts/build/build.py list                     # что вообще можно собрать
    scripts/build/build.py base all                 # 4 базы (pcl после ros2-zenoh)
    scripts/build/build.py base depthai
    scripts/build/build.py service oak-d            # один сервис (Pi ищется сам)
    scripts/build/build.py pi vision                # все сервисы Vision Pi
                                                    # (общий образ сообщений — первым,
                                                    # если он нужен сервисам плана)
    scripts/build/build.py all                      # базы + все три Pi
    scripts/build/build.py service quest --dry-run  # показать BUILD_*, не собирать
    scripts/build/build.py base ros2-zenoh --platform linux/amd64    # база под amd64:
    scripts/build/build.py service quest --platform linux/amd64      # теги с хвостом -amd64

Push: образы сервисов собираются FROM localhost:5000/... (базы), а
docker-container билдер берёт FROM из registry, а не из локального daemon.
Поэтому по умолчанию push в локальный registry включён, если он отвечает
(`--push` / `--no-push` — явно). Без registry: `docker run -d -p 5000:5000
--restart=always --name registry registry:2`.

База с неизменёнными входами не собирается, как в CI (#6657): тег по хешу
входов (`<база>-<distro>-in-<хеш>`) уже в реестре, куда идёт push, — плавающие
теги базы переводятся на него (scripts/ci/point_base_tags.py). Повтор сборки
при всех слоях из кеша дал бы новый digest, и сервисы, консоль площадки в том
числе, потеряли бы кеш FROM. Собрать заново — `--no-cache`.
"""

from __future__ import annotations

import argparse
import functools
import importlib.util
import json
import os
import shlex
import subprocess
import sys
import urllib.error
import urllib.request
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
MANIFEST = REPO_ROOT / "docker" / "build-manifest.yaml"
GEN = REPO_ROOT / "scripts" / "ci" / "gen_build_matrix.py"
BUILDX = REPO_ROOT / "scripts" / "build" / "buildx_build.sh"
SOURCE_HASH = REPO_ROOT / "scripts" / "ci" / "source_hash.sh"
POINT_BASE_TAGS = REPO_ROOT / "scripts" / "ci" / "point_base_tags.py"
MANIFEST_ACCEPT = ", ".join(
    (
        "application/vnd.docker.distribution.manifest.v2+json",
        "application/vnd.oci.image.manifest.v1+json",
        "application/vnd.docker.distribution.manifest.list.v2+json",
        "application/vnd.oci.image.index.v1+json",
    )
)
PRE_BUILD_HOOKS = {
    "fetch_hailort_wheel": REPO_ROOT / "scripts" / "ci" / "fetch_hailort_wheel.sh"
}
PIS = ("main", "sound", "vision")


def _gen(*args: str) -> object:
    out = subprocess.run(
        [sys.executable, str(GEN), "--manifest", str(MANIFEST), *args],
        check=True,
        capture_output=True,
        text=True,
        cwd=REPO_ROOT,
    )
    return json.loads(out.stdout)


def _common(ros_distro: str | None, platform: str | None) -> list[str]:
    """Общие аргументы генератора. Платформа не по умолчанию даёт тегам хвост
    `-<arch>` (#5573): образ под linux/amd64 не ложится под имя образа робота."""
    extra = ["--ros-distro", ros_distro] if ros_distro else []
    return extra + (["--platform", platform] if platform else [])


@functools.lru_cache(maxsize=None)
def effective_ros_distro(ros_distro: str | None) -> str:
    """Дистрибутив сборки: явный --ros-distro или defaults.ros_distro манифеста — как решает генератор.

    Нужен buildx_build.sh для имени registry-кеша: у дистрибутива, отличного от humble, кеш свой
    (<service>-<distro>-buildcache), иначе сборка Lyrical затёрла бы кеш Humble (#6302).
    """
    if ros_distro:
        return ros_distro
    import yaml

    return str(yaml.safe_load(MANIFEST.read_text(encoding="utf-8"))["defaults"]["ros_distro"])


def base_entries(ros_distro: str | None, platform: str | None = None) -> list[dict]:
    """Базы в порядке сборки: зависимости (pcl ← ros2-zenoh) — после целей."""
    bases = _gen("--mode", "base", *_common(ros_distro, platform))
    ordered: list[dict] = []
    pending = {name: entries[0] for name, entries in bases.items()}
    while pending:
        ready = [
            n
            for n, e in pending.items()
            if all(d not in pending for d in e["depends_on"].split())
        ]
        if not ready:
            raise SystemExit(f"base_images: цикл в depends_on: {sorted(pending)}")
        for n in ready:
            ordered.append(pending.pop(n))
    return ordered


def pi_entries(
    pi: str, docker_tag: str, ros_distro: str | None, platform: str | None = None
) -> list[dict]:
    """Сервисы Pi по волнам — тот же порядок, что у wave-job'ов CI."""
    extra = _common(ros_distro, platform)
    waves = _gen("--pi", pi, "--docker-tag", docker_tag, *extra, "--mode", "waves")
    return [entry for wave in waves for entry in wave]


def msgs_entry(ros_distro: str | None, platform: str | None = None) -> dict:
    """Общий образ ROS-сообщений — собирать ДО сервисов с MSGS_IMAGE."""
    return _gen("--mode", "msgs", *_common(ros_distro, platform))


def with_msgs(
    plan: list[dict], ros_distro: str | None, platform: str | None = None
) -> list[dict]:
    """Ставит общий образ сообщений первым, если он нужен хоть одному сервису
    плана (как job msgs перед волнами в CI)."""
    if any("MSGS_IMAGE=" in e["build_args"] for e in plan):
        return [msgs_entry(ros_distro, platform), *plan]
    return plan


def registry_up(host: str) -> bool:
    try:
        with urllib.request.urlopen(
            f"http://{host}/v2/", timeout=2
        ):  # noqa: S310 — локальный registry
            return True
    except (urllib.error.URLError, OSError):
        return False


def input_image_in_registry(entry: dict, registry: str) -> bool:
    """База с такими входами уже в реестре: тег `image` элемента базы отвечает 200.

    Спрашиваем только у реестра, куда идёт push: тег входов называет реестр из
    манифеста, в другом его не ищем. У сервисов `floating_tags` нет — для них
    всегда False. Реестр не ответил — False: база соберётся, как раньше.
    """
    image = entry.get("image", "")
    if not image or not entry.get("floating_tags"):
        return False
    host, _, rest = image.partition("/")
    if host != registry or ":" not in rest:
        return False
    repo, tag = rest.rsplit(":", 1)
    request = urllib.request.Request(  # noqa: S310 — локальный registry
        f"http://{host}/v2/{repo}/manifests/{tag}", method="HEAD", headers={"Accept": MANIFEST_ACCEPT}
    )
    try:
        with urllib.request.urlopen(request, timeout=10):  # noqa: S310
            return True
    except (urllib.error.URLError, OSError):
        return False


@functools.lru_cache(maxsize=None)
def _point_base_tags():
    spec = importlib.util.spec_from_file_location("point_base_tags", POINT_BASE_TAGS)
    assert spec is not None and spec.loader is not None, POINT_BASE_TAGS
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def point_floating_tags(entry: dict) -> list[str]:
    """Плавающие теги базы → образ её входов (тот же манифест). Строки «было → стало» для журнала."""
    module = _point_base_tags()
    registry = module.Registry("http://" + entry["image"].split("/", 1)[0])
    return module.point(registry, entry["image"], entry["floating_tags"].splitlines())


def build_env(entry: dict, args: argparse.Namespace, push: bool) -> dict[str, str]:
    build_args = [a for a in entry["build_args"].splitlines() if a]
    if entry.get("source_hash_arg"):
        digest = subprocess.run(
            ["bash", str(SOURCE_HASH), entry["source_hash_spec"]],
            check=True,
            capture_output=True,
            text=True,
            cwd=REPO_ROOT,
        ).stdout.strip()
        build_args.append(f"{entry['source_hash_arg']}={digest}")
    return {
        "BUILD_SERVICE_NAME": entry["name"],
        "BUILD_DOCKERFILE": entry["dockerfile"],
        "BUILD_CONTEXT": entry["build_context"],
        "BUILD_PLATFORM": args.platform,
        "BUILD_TAGS": entry["tags"],
        "BUILD_ARGS": "\n".join(build_args),
        "BUILD_SUBMODULE_SHA": entry.get("submodule_sha", ""),
        "BUILD_LOAD_ONLY": "false" if push else "true",
        "BUILD_LOCAL_REGISTRY": args.registry,
        "BUILD_CACHE": "false" if args.no_registry_cache else "true",
        "BUILD_ROS_DISTRO": effective_ros_distro(args.ros_distro),
        "BUILD_NO_CACHE": "true" if args.no_cache else "false",
        "BUILD_PROGRESS": args.progress,
    }


def run_one(entry: dict, args: argparse.Namespace, push: bool) -> bool:
    env = build_env(entry, args, push)
    hook = entry.get("pre_build")
    print(f"\n━━━ {entry['name']} ━━━", flush=True)
    if args.dry_run:
        if hook:
            print(f"  pre_build: bash {PRE_BUILD_HOOKS[hook].relative_to(REPO_ROOT)}")
        for k, v in env.items():
            print(f"  {k}={shlex.quote(v)}")
        return True
    if push and not args.no_cache and input_image_in_registry(entry, args.registry):
        print(f"  входы базы не менялись — сборка не нужна: {entry['image']}", flush=True)
        module = _point_base_tags()
        try:
            for line in point_floating_tags(entry):
                print(f"  {line}", flush=True)
        except (module.PointError, module.RegistryError) as exc:
            print(f"  ❌ плавающие теги не переведены: {exc}", flush=True)
            return False
        return True
    if hook:
        subprocess.run(["bash", str(PRE_BUILD_HOOKS[hook])], check=True, cwd=REPO_ROOT)
    rc = subprocess.run(
        ["bash", str(BUILDX)], env={**os.environ, **env}, cwd=REPO_ROOT
    ).returncode
    return rc == 0


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(
        description=__doc__.split("\n\n")[0],
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__.split("\n\n", 1)[1],
    )
    p.add_argument("what", choices=["list", "base", "service", "pi", "all"])
    p.add_argument(
        "names", nargs="*", help="base: имя|all; service: имена; pi: main|sound|vision"
    )
    p.add_argument(
        "--docker-tag",
        default="local",
        help="dev|test|latest|local (как в CI), по умолчанию local",
    )
    p.add_argument("--ros-distro", default=None)
    p.add_argument(
        "--platform",
        default="linux/arm64",
        help="linux/arm64 — образы робота; linux/amd64 — те же цели с хвостом -amd64 в тегах",
    )
    p.add_argument("--registry", default="localhost:5000")
    push = p.add_mutually_exclusive_group()
    push.add_argument("--push", dest="push", action="store_true", default=None)
    push.add_argument("--no-push", dest="push", action="store_false")
    p.add_argument(
        "--no-cache", action="store_true", help="buildx --no-cache (force rebuild)"
    )
    p.add_argument(
        "--no-registry-cache", action="store_true", help="без --cache-from/--cache-to"
    )
    p.add_argument("--progress", default="plain")
    p.add_argument(
        "--dry-run", action="store_true", help="показать BUILD_* и не собирать"
    )
    p.add_argument(
        "--keep-going", action="store_true", help="не останавливаться на первой ошибке"
    )
    args = p.parse_args(argv)

    bases = base_entries(args.ros_distro, args.platform)
    by_pi = {
        pi: pi_entries(pi, args.docker_tag, args.ros_distro, args.platform)
        for pi in PIS
    }

    if args.what == "list":
        print("base:    " + " ".join(e["name"] for e in bases))
        for pi, entries in by_pi.items():
            print(f"{pi + ':':8} " + " ".join(e["name"] for e in entries))
        return 0

    if args.what == "base":
        wanted = set(args.names or ["all"])
        plan = bases if "all" in wanted else [e for e in bases if e["name"] in wanted]
        unknown = wanted - {"all"} - {e["name"] for e in bases}
    elif args.what == "service":
        if not args.names:
            p.error("service: укажите имя сервиса (см. `build.py list`)")
        everything = [e for entries in by_pi.values() for e in entries]
        plan = [e for e in everything if e["name"] in set(args.names)]
        unknown = set(args.names) - {e["name"] for e in everything}
    elif args.what == "pi":
        unknown = set(args.names) - set(PIS)
        plan = [e for pi in args.names if pi in by_pi for e in by_pi[pi]]
        if not args.names:
            p.error("pi: укажите один или несколько из: " + " ".join(PIS))
    else:  # all
        plan = bases + [e for pi in PIS for e in by_pi[pi]]
        unknown = set()
    if unknown:
        p.error(
            f"неизвестные имена: {' '.join(sorted(unknown))} (см. `build.py list`). Образ только площадки "
            "(site_only в docker/build-manifest.yaml, например quest) собирается с --platform linux/amd64"
        )
    plan = with_msgs(plan, args.ros_distro, args.platform)

    do_push = args.push
    if do_push is None:
        do_push = registry_up(args.registry)
        print(
            f"registry {args.registry}: {'доступен → push включён' if do_push else 'не отвечает → только --load'}"
            " (--push/--no-push — явно)"
        )
    if not args.dry_run and not os.access(BUILDX, os.R_OK):
        raise SystemExit(f"не найден {BUILDX}")

    failed: list[str] = []
    built = 0
    for entry in plan:
        if run_one(entry, args, do_push):
            built += 1
            continue
        failed.append(entry["name"])
        if not args.keep_going:
            break

    print(
        f"\nИтог: {built}/{len(plan)} собрано"
        + (f", упали: {' '.join(failed)}" if failed else "")
    )
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
